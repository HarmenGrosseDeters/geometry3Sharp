using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> Box trees: winding numbers with a filter, bottom-up builds, tree measures, negative limits, IsValid (#3898, package 12) </summary>
    public class BoxTreeStateTests
    {
        static DMesh3 Sphere(double radius, Vector3d center, int n = 8)
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube() { EdgeVertices = n, Radius = radius }.Generate().MakeDMesh();
            MeshTransforms.Translate(m, center);
            return m;
        }

        // two unit spheres, 5 apart; the triangles below nFirst are the first one
        static DMesh3 TwoSpheres(out int nFirst)
        {
            DMesh3 m = Sphere(1, Vector3d.Zero);
            nFirst = m.MaxTriangleID;
            MeshEditor.Append(m, Sphere(1, new Vector3d(5, 0, 0)));
            return m;
        }

        static Vector3d[] Points(int n, int seed, double lo, double hi)
        {
            var rand = new Random(seed);
            return Enumerable.Range(0, n).Select(i => new Vector3d(lo + (hi - lo) * rand.NextDouble(), 3 * rand.NextDouble() - 1.5, 3 * rand.NextDouble() - 1.5)).ToArray();
        }

        static List<int> Leaves(DMeshAABBTree3 tree)
        {
            var found = new List<int>();
            tree.DoTraversal(new DMeshAABBTree3.TreeTraversal() { NextTriangleF = found.Add });
            return found;
        }

        // ---- winding numbers with TriangleFilterF ----

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void WindingNumbers_WithAFilter_AreThoseOfThePassingTriangles(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 plain = TwoSpheres(out int nFirst), m = Invariance.Transformed(plain, s);
            var tree = new DMeshAABBTree3(m, true);
            var reference = new DMeshAABBTree3(plain, true) { TriangleFilterF = t => t < nFirst };
            foreach (Vector3d q in Points(60, 1, -2, 7)) {
                Vector3d p = s.Apply(q);
                double w1 = q.Length < 0.95 ? 1 : 0, w2 = (q - new Vector3d(5, 0, 0)).Length < 0.95 ? 1 : 0;
                if (Math.Abs(q.Length - 0.98) < 0.03 || Math.Abs((q - new Vector3d(5, 0, 0)).Length - 0.98) < 0.03)
                    continue;       // (between the sphere and its triangles)
                tree.TriangleFilterF = t => t < nFirst;
                double w = tree.WindingNumber(p);
                Assert.Equal(w1, w, 6);
                Assert.Equal(w, tree.FastWindingNumber(p));
                if (s.IsExact)
                    Assert.Equal(reference.WindingNumber(q), w);
                Assert.Equal(tree.IsInside(p), w > 0.5);
                tree.TriangleFilterF = t => t >= nFirst;            // changed without a rebuild
                Assert.Equal(w2, tree.WindingNumber(p), 6);
                tree.TriangleFilterF = t => false;
                Assert.Equal(0.0, tree.WindingNumber(p));
                tree.TriangleFilterF = null;
                Assert.Equal(w1 + w2, tree.WindingNumber(p), 6);
                Assert.Equal(w1 + w2, tree.FastWindingNumber(p), 1);
            }
        }

        [Fact]
        public void WindingNumbers_WithAFilter_SpecialPoints()
        {
            // the filter leaves a unit cube of a mesh with a gap in its ids
            DMesh3 m = new TrivialBox3Generator() { Box = new Box3d(Vector3d.Zero, new Vector3d(1, 1, 1)) }.Generate().MakeDMesh();
            int nBox = m.MaxTriangleID;
            MeshEditor.Append(m, Sphere(3, Vector3d.Zero));
            m.RemoveTriangle(nBox + 3);
            var tree = new DMeshAABBTree3(m, true) { TriangleFilterF = t => { Assert.True(m.IsTriangle(t)); return t < nBox; } };
            Assert.Equal(1.0, tree.WindingNumber(Vector3d.Zero), 12);
            Assert.Equal(0.5, tree.WindingNumber(new Vector3d(1, 0.25, 0.125)), 12);        // on a face
            Assert.Equal(0.25, tree.WindingNumber(new Vector3d(1, 1, 0.125)), 12);          // on an edge
            Assert.Equal(0.125, tree.WindingNumber(new Vector3d(1, 1, 1)), 12);             // on a corner
            Assert.Equal(0.0, tree.WindingNumber(new Vector3d(1, 1.5, 0.125)), 12);         // in the plane of a face
            Assert.Equal(0.0, tree.WindingNumber(new Vector3d(double.NaN, 0, 0)));
            Assert.Equal(0.0, tree.FastWindingNumber(new Vector3d(double.PositiveInfinity, 0, 0)));
            m.SetVertex(0, new Vector3d(-1, -1, -1.5));
            Assert.ThrowsAny<Exception>(() => tree.WindingNumber(Vector3d.Zero));
            Assert.ThrowsAny<Exception>(() => tree.FastWindingNumber(Vector3d.Zero));
        }

        [Fact]
        public void WindingDecisions_WithAFilter()
        {
            DMesh3 m = TwoSpheres(out int nFirst);
            var tree = new DMeshAABBTree3(m, true);
            Vector3d inSecond = new Vector3d(5, 0.01, 0.02);
            for (int i = 0; i < 100; ++i)
                Assert.True(tree.FastWindingFor(inSecond, 0.5) > 0.5);      // (often enough that the fast decision is built)
            tree.TriangleFilterF = t => t < nFirst;
            Assert.False(tree.FastWindingFor(inSecond, 0.5) > 0.5);
            Assert.False(tree.FastWindingBetween(inSecond, 0.5, 0.25, 0) > 0.25);
            Assert.Equal((float)tree.FastWindingNumber(inSecond), tree.FastWindingFloat(inSecond));
            Assert.True(tree.FastWindingFor(new Vector3d(0.1, 0, 0), 0.5) > 0.5);
        }

        [Fact]
        public void IsInsideBatch_WithAFilter_AllMethodsAgree()
        {
            DMesh3 m = TwoSpheres(out int nFirst);
            Vector3d[] points = Points(500, 2, -2, 7).Where(p => Math.Abs(p.Length - 0.98) > 0.03).ToArray();
            foreach (bool parallel in new[] { false, true }) {
                foreach (InsideMethod method in Enum.GetValues(typeof(InsideMethod))) {
                    var tree = new DMeshAABBTree3(m, true) { TriangleFilterF = t => t < nFirst };
                    var found = new InsideStatus[points.Length];
                    Assert.Equal(BatchStatus.Ok, MeshBatchQueries.IsInsideBatch(tree, points, found, method, new BatchOptions() { Parallel = parallel }));
                    for (int i = 0; i < points.Length; ++i)
                        Assert.Equal(points[i].Length < 0.98 ? InsideStatus.Inside : InsideStatus.Outside, found[i]);
                }
            }
        }

        [Theory]
        [InlineData(MeshDeviation.Signs.WindingNumber)]
        [InlineData(MeshDeviation.Signs.ExactWindingNumber)]
        public void MeshDeviation_SignsOfAFilteredReference(MeshDeviation.Signs sign)
        {
            DMesh3 m = TwoSpheres(out int nFirst);
            DMesh3 probe = Sphere(0.25, new Vector3d(5, 0, 0));     // inside of the second sphere, which the filter drops
            var d = new MeshDeviation(probe, m) { Sign = sign, ReferenceSpatial = new DMeshAABBTree3(m, true) { TriangleFilterF = t => t < nFirst } };
            Assert.True(d.Compute());
            Assert.All(probe.VertexIndices(), v => Assert.InRange(d.VertexDeviation[v], 3.7, 4.3));
        }

        [Fact]
        public void WindingGrids_OfAFilteredTree()
        {
            DMesh3 m = TwoSpheres(out int nFirst);
            Func<DMeshAABBTree3> filtered = () => new DMeshAABBTree3(m, true) { TriangleFilterF = t => t < nFirst };
            foreach (var mode in new[] { MeshWindingNumberGrid.ComputeModes.FullGrid, MeshWindingNumberGrid.ComputeModes.NarrowBand }) {
                var grid = new MeshWindingNumberGrid(m, filtered(), 0.25) { ComputeMode = mode };
                grid.Compute();
                Vector3i dim = grid.Dimensions;
                int inside = 0;
                for (int k = 0; k < dim.z; ++k)
                    for (int j = 0; j < dim.y; ++j)
                        for (int i = 0; i < dim.x; ++i) {
                            Vector3d c = (Vector3d)grid.CellCenter(i, j, k);
                            if (Math.Abs(c.Length - 0.98) < 0.03) continue;
                            Assert.Equal(c.Length < 0.98, grid[i, j, k] > 0.5f);
                            if (c.Length < 0.98) ++inside;
                        }
                Assert.True(inside > 100);
            }
        }

        // the filter leaves the lower half of a closed sphere, which is open: a value may not be copied across its rim
        [Theory]
        [InlineData(false, 1)]
        [InlineData(false, 100000)]
        [InlineData(true, 1)]
        public void WindingOctree_OfAFilteredTree_CopiesNoValues(bool exact, int openMinTriangles)
        {
            DMesh3 m = Sphere(1, Vector3d.Zero, 12);
            if (openMinTriangles == 1)
                m.RemoveTriangle(m.TriangleIndices().First(t => m.GetTriCentroid(t).z > 0.9));     // (open: the other way to copy values)
            Func<bool, WindingNumberOctree> build = propagate => {
                var tree = new DMeshAABBTree3(m, true) { TriangleFilterF = t => m.GetTriCentroid(t).z < 0 };
                var o = new WindingNumberOctree(m, tree) { MaxDepth = 4, UseExactWinding = exact, PropagateValues = propagate, OpenPropagateMinTriangles = openMinTriangles };
                o.Build();
                return o;
            };
            WindingNumberOctree a = build(false), b = build(true);
            Assert.Equal(a.SurfaceCells, b.SurfaceCells);
            for (int k = 0; k <= a.LeafCount; ++k)
                for (int j = 0; j <= a.LeafCount; j += 3)
                    for (int i = 0; i <= a.LeafCount; i += 3)
                        Assert.Equal(a.NodeValue(new Vector3i(i, j, k)), b.NodeValue(new Vector3i(i, j, k)));
        }

        // building again on the same grid keeps the values, but not those of other triangles
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void WindingOctree_BuiltAgainWithAnotherFilter(bool exact)
        {
            DMesh3 m = TwoSpheres(out int nFirst);
            m.RemoveTriangle(0);
            var filters = new Func<int, bool>[] { null, t => t < nFirst, t => t >= nFirst, null };
            var tree = new DMeshAABBTree3(m, true);
            var origin = new Vector3d(-2, -2, -2);
            var again = new WindingNumberOctree(m, tree) { UseExactWinding = exact };
            foreach (var filter in filters) {
                tree.TriangleFilterF = filter;
                again.BuildOnGrid(origin, 0.625, 4);
                var fresh = new WindingNumberOctree(m, tree) { UseExactWinding = exact };
                fresh.BuildOnGrid(origin, 0.625, 4);
                Assert.Equal(fresh.SurfaceCells, again.SurfaceCells);
                for (int k = 0; k <= 8; k += 2)
                    for (int j = 0; j <= 8; j += 2)
                        for (int i = 0; i <= 16; ++i)
                            Assert.Equal(fresh.NodeValue(new Vector3i(i, j, k)), again.NodeValue(new Vector3i(i, j, k)));
            }
        }

        // values read after the build, while a filter is set, are not kept either
        [Theory]
        [InlineData(false, 100000, false)]
        [InlineData(true, 100000, false)]
        [InlineData(false, 1, false)]       // (the open mesh: the other cache, with two ways to read it)
        [InlineData(false, 1, true)]
        public void WindingOctree_NodesReadWithAFilter_AreNotKept(bool exact, int openMinTriangles, bool unpropagated)
        {
            DMesh3 m = TwoSpheres(out int nFirst);
            m.RemoveTriangle(0);
            var tree = new DMeshAABBTree3(m, true);
            var origin = new Vector3d(-2, -2, -2);
            Func<WindingNumberOctree> create = () => new WindingNumberOctree(m, tree) { UseExactWinding = exact, OpenPropagateMinTriangles = openMinTriangles, RegionF = (min, size) => min.x < 6 };
            WindingNumberOctree again = create(), fresh = create();
            again.BuildOnGrid(origin, 0.625, 4);
            tree.TriangleFilterF = t => t < nFirst;
            foreach (int i in Enumerable.Range(0, 17)) {
                foreach (var node in new[] { new Vector3i(i, 3, 4), new Vector3i(i, 4, 3) }) {
                    if (unpropagated) again.UnpropagatedNodeValue(node); else again.NodeValue(node);
                }
            }
            tree.TriangleFilterF = null;
            again.BuildOnGrid(origin, 0.625, 4);
            fresh.BuildOnGrid(origin, 0.625, 4);
            for (int i = 0; i <= 16; ++i) {
                foreach (var node in new[] { new Vector3i(i, 3, 4), new Vector3i(i, 4, 3) }) {
                    Assert.Equal(fresh.NodeValue(node) > 0.5, again.NodeValue(node) > 0.5);
                    Assert.Equal(fresh.UnpropagatedNodeValue(node), again.UnpropagatedNodeValue(node));
                }
            }
        }

        // a triangle with a vertex that is not finite has no solid angle, with a filter as without
        [Theory]
        [InlineData(double.NaN)]
        [InlineData(double.PositiveInfinity)]
        public void WindingNumber_WithAFilter_SkipsTrianglesThatAreNotFinite(double x)
        {
            for (int corner = 0; corner < 3; ++corner) {
                DMesh3 m = Sphere(1, Vector3d.Zero);
                int[] v = Enumerable.Range(0, 3).Select(i => m.AppendVertex(i == corner ? new Vector3d(1, x, 0) : new Vector3d(3 + i, i * i, 0))).ToArray();
                m.AppendTriangle(v[0], v[1], v[2]);
                var tree = new DMeshAABBTree3(m, true) { TriangleFilterF = t => true };
                Assert.Equal(1.0, tree.WindingNumber(new Vector3d(0.1, 0.2, 0.3)), 9);
                Assert.Equal(1.0, tree.FastWindingNumber(new Vector3d(0.1, 0.2, 0.3)), 9);
                Assert.Equal(0.0, tree.WindingNumber(new Vector3d(0.1, 2, 0.3)), 9);
            }
        }

        // ---- building ----

        static IEnumerable<DMeshAABBTree3.ClusterPolicy> Policies => new[] { DMeshAABBTree3.ClusterPolicy.Fastest, DMeshAABBTree3.ClusterPolicy.FastVolumeMetric, DMeshAABBTree3.ClusterPolicy.MinimalVolume };

        [Theory]
        [InlineData(0)]
        [InlineData(339)]       // about here the volume of a box overflows
        [InlineData(340)]
        [InlineData(341)]
        [InlineData(342)]
        [InlineData(343)]
        [InlineData(344)]
        [InlineData(400)]
        [InlineData(500)]
        public void BottomUpBuild_HoldsEveryTriangleOnce_AtEverySize(int exponent)
        {
            double size = Math.Pow(2, exponent);
            DMesh3 m = Sphere(size, Vector3d.Zero, 6);
            foreach (var policy in Policies) {
                var tree = new DMeshAABBTree3(m);
                tree.Build(DMeshAABBTree3.BuildStrategy.BottomUpFromOneRings, policy);
                Assert.Equal(m.TriangleIndices(), Leaves(tree).OrderBy(t => t));
                foreach (Vector3d q in Points(20, 3, -1.5, 1.5)) {
                    if (Math.Abs(q.Length - 0.97) > 0.04)
                        Assert.Equal(q.Length < 0.97, tree.IsInside(size * q));
                }
            }
        }

        [Theory]
        [InlineData(1)]
        [InlineData(0)]
        [InlineData(-7)]
        [InlineData(3)]
        [InlineData(1000)]
        public void BottomUpBuild_EveryLookahead(int lookahead)
        {
            DMesh3 m = Sphere(1, Vector3d.Zero, 6);
            Func<int, DMeshAABBTree3> build = n => {
                var tree = new DMeshAABBTree3(m) { BottomUpClusterLookahead = n };
                tree.Build(DMeshAABBTree3.BuildStrategy.BottomUpFromOneRings);
                return tree;
            };
            DMeshAABBTree3 t = build(lookahead);
            Assert.Equal(m.TriangleIndices(), Leaves(t).OrderBy(x => x));
            if (lookahead < 1)
                Assert.Equal(Leaves(build(1)), Leaves(t));
        }

        // the greedy search pairs each box with the cheapest of the next ones: a longer search gives tighter boxes than none
        [Fact]
        public void BottomUpBuild_TheSearchTightensTheBoxes()
        {
            DMesh3 m = Sphere(1, Vector3d.Zero, 12);
            Func<DMeshAABBTree3.ClusterPolicy, double> volume = policy => {
                var tree = new DMeshAABBTree3(m);
                tree.Build(DMeshAABBTree3.BuildStrategy.BottomUpFromOneRings, policy);
                return tree.TotalVolume();
            };
            double fastest = volume(DMeshAABBTree3.ClusterPolicy.Fastest), search = volume(DMeshAABBTree3.ClusterPolicy.FastVolumeMetric), minimal = volume(DMeshAABBTree3.ClusterPolicy.MinimalVolume);
            Assert.True(search < 0.6 * fastest && minimal < 0.7 * fastest, minimal + ", " + search + ", " + fastest);
        }

        [Fact]
        public void Rebuild_WithTheLegacyWindingCache()
        {
            DMesh3 m = Sphere(1, Vector3d.Zero, 12);
            var tree = new DMeshAABBTree3(m, true) { ForceLegacyWindingCache = true };
            var p = new Vector3d(3, 0.1, 0.2);
            Assert.Equal(0.0, tree.WindingNumber(p), 6);
            tree.Build(DMeshAABBTree3.BuildStrategy.BottomUpFromOneRings);
            Assert.Equal(0.0, tree.WindingNumber(p), 6);
            Assert.Equal(1.0, tree.WindingNumber(Vector3d.Zero), 6);
        }

        [Fact]
        public void IsValid_OnlyAfterBuild()
        {
            foreach (DMesh3 m in new[] { new DMesh3(), Sphere(1, Vector3d.Zero) }) {
                var tree = new DMeshAABBTree3(m);
                Assert.False(tree.IsValid);
                Assert.Equal(BatchStatus.MeshModified, MeshBatchQueries.AnyHitBatch(tree, new Ray3d[1], new bool[1]));
                tree.Build();
                Assert.True(tree.IsValid);
                Assert.Equal(BatchStatus.Ok, MeshBatchQueries.AnyHitBatch(tree, new Ray3d[1], new bool[1]));
                m.AppendTriangle(m.AppendVertex(Vector3d.Zero), m.AppendVertex(Vector3d.AxisX), m.AppendVertex(Vector3d.AxisY));
                Assert.False(tree.IsValid);
            }
        }

        // ---- measures ----

        [Fact]
        public void TotalVolumeAndExtents_OfOneBox()
        {
            // two triangles in one leaf: the root is the only box, the unit cube
            var m = new DMesh3();
            foreach (var v in new[] { Vector3d.Zero, new Vector3d(1, 0, 0), new Vector3d(1, 1, 1), new Vector3d(0, 1, 0) })
                m.AppendVertex(v);
            m.AppendTriangle(0, 1, 2); m.AppendTriangle(0, 2, 3);
            var tree = new DMeshAABBTree3(m, true);
            Assert.Equal(1.0, tree.TotalVolume(), 9);
            Assert.Equal(1.5, tree.TotalExtentSum(), 9);
            var points = new PointAABBTree3(m, true);
            Assert.Equal(1.0, points.TotalVolume(), 4);
            Assert.Equal(1.5, points.TotalExtentSum(), 4);
        }

        [Fact]
        public void TotalVolumeAndExtents_WithoutTriangles_AreZero()
        {
            var tree = new DMeshAABBTree3(new DMesh3(), true);
            Assert.Equal((0.0, 0.0), (tree.TotalVolume(), tree.TotalExtentSum()));
            var points = new PointAABBTree3(new DMesh3(), true);
            Assert.Equal((0.0, 0.0), (points.TotalVolume(), points.TotalExtentSum()));
            // not built, or built before the last change: refused, as every query
            DMesh3 m = Sphere(1, Vector3d.Zero);
            foreach (bool built in new[] { false, true }) {
                tree = new DMeshAABBTree3(m, built);
                points = new PointAABBTree3(m, built);
                foreach (int t in m.TriangleIndices().ToArray())
                    m.RemoveTriangle(t);
                foreach (var measure in new Func<double>[] { tree.TotalVolume, tree.TotalExtentSum, points.TotalVolume, points.TotalExtentSum })
                    Assert.Contains("mesh has been modified", Assert.Throws<Exception>(() => measure()).Message);
                m = Sphere(1, Vector3d.Zero);
            }
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void TotalVolumeAndExtents_FollowTheSize(string name)
        {
            Similarity s = Similarity.ByName(name);
            if (s.IsRotated)
                return;         // (other boxes)
            DMesh3 m = Sphere(1, Vector3d.Zero);
            var a = new DMeshAABBTree3(m, true);
            var b = new DMeshAABBTree3(Invariance.Transformed(m, s), true);
            Assert.InRange(b.TotalVolume() / (a.TotalVolume() * s.Scale * s.Scale * s.Scale), 0.99, 1.01);       // (a midpoint split can differ by a rounding)
            Assert.InRange(b.TotalExtentSum() / (a.TotalExtentSum() * s.Scale), 0.99, 1.01);       // (a midpoint split can differ by a rounding)
            if (s.IsExact)
                Assert.Equal(a.TotalExtentSum() * s.Scale, b.TotalExtentSum());
        }

        [Fact]
        public void TotalVolume_OfALargeMesh_IsFinite()
        {
            double s = Math.Pow(2, 50);
            double unit = new DMeshAABBTree3(Sphere(1, Vector3d.Zero), true).TotalVolume(), large = new DMeshAABBTree3(Sphere(s, Vector3d.Zero), true).TotalVolume();
            Assert.Equal(unit * s * s * s, large);
        }

        // ---- limits ----

        [Theory]
        [InlineData(-1.0)]
        [InlineData(-1e200)]
        [InlineData(double.NegativeInfinity)]
        [InlineData(0.0)]
        public void NothingIsCloserThanANegativeLimit(double limit)
        {
            DMesh3 m = Sphere(1, Vector3d.Zero);
            var tree = new DMeshAABBTree3(m, true);
            var near = new DMeshAABBTree3(Sphere(1, new Vector3d(2.1, 0, 0)), true);
            var p = new Vector3d(1.1, 0.1, 0.1);
            Assert.Equal(-1, tree.FindNearestTriangle(p, limit));
            Assert.Equal(-1, tree.FindNearestTriangle(p, out double dSqr, limit));
            Assert.Equal(0.0, dSqr);
            Assert.Equal(-1, tree.FindNearestVertex(p, limit));
            Assert.Equal(Index2i.Max, tree.FindNearestTriangles(near, null, out double d, limit));
            Assert.Equal(0.0, d);
            Assert.Equal(-1, new PointAABBTree3(m, true).FindNearestPoint(p, limit));
            var circle = Enumerable.Range(0, 32).Select(i => new Vector3d(Math.Cos(i * Math.PI / 16), Math.Sin(i * Math.PI / 16), 0)).ToArray();
            Assert.Equal(double.MaxValue, new DCurve3BoxTree(new DCurve3(circle, true)).SquaredDistance(p, out int seg, out double segT, limit));
            Assert.Equal(-1, seg);
            Assert.Equal(double.MaxValue, new Polygon2dBoxTree(new Polygon2d(circle.Select(v => v.xy))).SquaredDistance(p.xy, out seg, out segT, limit));
            Assert.Equal(-1, seg);
        }

        // a segment at exactly the limit counts, also at 0; below 0 nothing does
        [Fact]
        public void CurveTrees_QueryOnTheCurve_WithALimit()
        {
            var square = new[] { new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(1, 1, 0), new Vector3d(0, 1, 0) };
            var curve = new DCurve3BoxTree(new DCurve3(square, true));
            var polygon = new Polygon2dBoxTree(new Polygon2d(square.Select(v => v.xy)));
            foreach (var p in new[] { new Vector3d(0, 0, 0), new Vector3d(0.5, 0, 0), new Vector3d(0.5, 1, 0) }) {
                Assert.Equal(0.0, curve.SquaredDistance(p, out int seg, out _, 0));
                Assert.InRange(seg, 0, 3);
                Assert.Equal(double.MaxValue, curve.SquaredDistance(p, out seg, out _, -1));
                Assert.Equal(-1, seg);
                Assert.Equal(0.0, polygon.SquaredDistance(p.xy, out seg, out _, 0));
                Assert.InRange(seg, 0, 3);
                Assert.Equal(double.MaxValue, polygon.SquaredDistance(p.xy, out seg, out _, -1));
                Assert.Equal(-1, seg);
            }
        }

        [Fact]
        public void NoTriangleAtAll_TheSquaredDistanceIsMaxValue()
        {
            var tree = new DMeshAABBTree3(Sphere(1, Vector3d.Zero), true) { TriangleFilterF = t => false };
            foreach (double limit in new[] { double.MaxValue, double.PositiveInfinity }) {
                Assert.Equal(-1, tree.FindNearestTriangle(Vector3d.Zero, out double dSqr, limit));
                Assert.Equal(double.MaxValue, dSqr);
                Assert.Equal(Index2i.Max, tree.FindNearestTriangles(tree, null, out double d, limit));
                Assert.Equal(double.MaxValue, d);
            }
        }

        [Fact]
        public void ALimitIsADistance()
        {
            DMesh3 m = Sphere(1, Vector3d.Zero);
            var tree = new DMeshAABBTree3(m, true);
            Vector3d v = m.GetVertex(0), p = 1.5 * v;               // 0.5 away from the vertex
            Assert.Equal(0, tree.FindNearestVertex(p, 0.51));
            Assert.Equal(-1, tree.FindNearestVertex(p, 0.49));
            Assert.NotEqual(-1, tree.FindNearestTriangle(p, 0.51));
            Assert.Equal(-1, tree.FindNearestTriangle(p, 0.49));
            Assert.Equal(0, tree.FindNearestVertex(p));
        }
    }
}
