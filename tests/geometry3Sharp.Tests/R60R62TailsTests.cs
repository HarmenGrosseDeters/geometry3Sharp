using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Regression, invariance, determinism, reuse, and ordinary-input compatibility tests for the R60/R62 tails:
    /// - R60: Polygon2dBoxTree (and GeneralPolygon2dBoxTree) on a one-vertex polygon
    /// - R62: CurveUtils2.SplitToTargetLength on an empty polygon and CurveUtils2.LaplacianSmooth on an empty open list
    /// All three fail on origin/master with IndexOutOfRangeException / ArgumentOutOfRangeException.
    /// </summary>
    public class R60R62TailsTests
    {
        static long Bits(double x) => BitConverter.DoubleToInt64Bits(x);

        // ---- R60: Polygon2dBoxTree & GeneralPolygon2dBoxTree on a one-vertex polygon -------------------------------

        [Fact]
        public void Polygon2dBoxTree_OneVertex_QueriesAndMaxDistAndGeneralPolygon()
        {
            // Null polygon still throws NullReferenceException.
            Assert.Throws<NullReferenceException>(() => new Polygon2dBoxTree(null));

            Vector2d v0 = new Vector2d(3.0, 4.0);
            var poly = new Polygon2d(new[] { v0 });
            var tree = new Polygon2dBoxTree(poly);

            // Origin query: distance = 5, squared = 25, seg = 0, t = 0, nearest = (3, 4).
            double d2 = tree.SquaredDistance(Vector2d.Zero, out int seg, out double segT);
            Assert.Equal(Bits(25.0), Bits(d2));
            Assert.Equal(0, seg);
            Assert.Equal(Bits(0.0), Bits(segT));
            Assert.Equal(Bits(25.0), Bits(tree.DistanceSquared(Vector2d.Zero)));
            Assert.Equal(Bits(5.0), Bits(tree.Distance(Vector2d.Zero)));
            Assert.Equal(v0, tree.NearestPoint(Vector2d.Zero));

            // Coincident query point: distance = 0, max_dist = 0 hits coincident point and misses distant point.
            Assert.Equal(Bits(0.0), Bits(tree.DistanceSquared(v0)));
            Assert.Equal(v0, tree.NearestPoint(v0));
            Assert.Equal(Bits(0.0), Bits(tree.SquaredDistance(v0, out int segZeroHit, out _, max_dist: 0.0)));
            Assert.Equal(0, segZeroHit);
            Assert.Equal(double.MaxValue, tree.SquaredDistance(Vector2d.Zero, out int segZeroMiss, out _, max_dist: 0.0));
            Assert.Equal(-1, segZeroMiss);

            // NaN query returns miss sentinel without throwing.
            Assert.Equal(double.MaxValue, tree.SquaredDistance(new Vector2d(double.NaN, 0.0), out int segNan, out _));
            Assert.Equal(-1, segNan);

            // max_dist strictly below 5 -> miss sentinel (double.MaxValue, -1); at or above 5 -> hit.
            double dMiss = tree.SquaredDistance(Vector2d.Zero, out int segMiss, out double tMiss, max_dist: 4.99);
            Assert.Equal(double.MaxValue, dMiss);
            Assert.Equal(-1, segMiss);
            Assert.Equal(0.0, tMiss);

            double dHit = tree.SquaredDistance(Vector2d.Zero, out int segHit, out _, max_dist: 5.0);
            Assert.Equal(Bits(25.0), Bits(dHit));
            Assert.Equal(0, segHit);

            // Repeated queries on the same tree instance are deterministic and bit-identical.
            Assert.Equal(Bits(d2), Bits(tree.DistanceSquared(Vector2d.Zero)));
            Assert.Equal(v0, tree.NearestPoint(Vector2d.Zero));

            // GeneralPolygon2dBoxTree with 1-vertex outer.
            var gpOuter = new GeneralPolygon2d(poly);
            var gpTreeOuter = new GeneralPolygon2dBoxTree(gpOuter);
            double outerD2 = gpTreeOuter.DistanceSquared(Vector2d.Zero, out int oHole, out int oSeg, out double oT);
            Assert.Equal(Bits(25.0), Bits(outerD2));
            Assert.Equal(-1, oHole);
            Assert.Equal(0, oSeg);
            Assert.Equal(Bits(0.0), Bits(oT));
            Assert.Equal(Bits(25.0), Bits(gpTreeOuter.DistanceSquared(Vector2d.Zero)));
            Assert.Equal(Bits(5.0), Bits(gpTreeOuter.Distance(Vector2d.Zero)));
            Assert.Equal(v0, gpTreeOuter.NearestPoint(Vector2d.Zero));

            // GeneralPolygon2dBoxTree with 1-vertex hole nearer than outer boundary (hits hole) and farther (hits outer).
            var gpHole = new GeneralPolygon2d(Polygon2d.MakeRectangle(Vector2d.Zero, 20.0, 20.0));
            gpHole.AddHole(new Polygon2d(new[] { new Vector2d(1.0, 0.0) }), bCheckContainment: false, bCheckOrientation: false);
            var gpTreeHole = new GeneralPolygon2dBoxTree(gpHole);
            double holeD2 = gpTreeHole.DistanceSquared(Vector2d.Zero, out int iHole, out int iSeg, out double iT);
            Assert.Equal(Bits(1.0), Bits(holeD2));
            Assert.Equal(0, iHole);
            Assert.Equal(0, iSeg);
            Assert.Equal(0.0, iT);
            Assert.Equal(new Vector2d(1.0, 0.0), gpTreeHole.NearestPoint(Vector2d.Zero));

            double farFromHoleD2 = gpTreeHole.DistanceSquared(new Vector2d(10.0, 0.0), out int farHole, out _, out _);
            Assert.Equal(Bits(0.0), Bits(farFromHoleD2));
            Assert.Equal(-1, farHole);

            // GeneralPolygon2dBoxTree with empty outer and 1-vertex hole still finds the hole vertex.
            var gpEmptyOuter = new GeneralPolygon2d(new Polygon2d());
            gpEmptyOuter.AddHole(new Polygon2d(new[] { new Vector2d(2.0, 0.0) }), bCheckContainment: false, bCheckOrientation: false);
            var gpTreeEmptyOuter = new GeneralPolygon2dBoxTree(gpEmptyOuter);
            double emptyOuterD2 = gpTreeEmptyOuter.DistanceSquared(Vector2d.Zero, out int eoHole, out int eoSeg, out double eoT);
            Assert.Equal(Bits(4.0), Bits(emptyOuterD2));
            Assert.Equal(0, eoHole);
            Assert.Equal(0, eoSeg);
            Assert.Equal(0.0, eoT);
            Assert.Equal(new Vector2d(2.0, 0.0), gpTreeEmptyOuter.NearestPoint(Vector2d.Zero));

            // Empty polygon still returns sentinel and throws in NearestPoint (unchanged from batch A).
            var emptyTree = new Polygon2dBoxTree(new Polygon2d());
            Assert.Equal(double.MaxValue, emptyTree.SquaredDistance(Vector2d.Zero, out int eSeg, out _));
            Assert.Equal(-1, eSeg);
            Assert.Throws<ArgumentOutOfRangeException>(() => emptyTree.NearestPoint(Vector2d.Zero));
        }

        [Theory]
        [MemberData(nameof(Similarity.Names2D), MemberType = typeof(Similarity))]
        public void Polygon2dBoxTree_OneVertex_AllSimilarities2D(string frameName)
        {
            Similarity s = Similarity.ByName(frameName);
            Vector2d v0 = new Vector2d(1.5, -2.25);
            Vector2d q = new Vector2d(-0.5, 1.75);

            var refTree = new Polygon2dBoxTree(new Polygon2d(new[] { v0 }));
            double refDist = refTree.Distance(q);
            Vector2d refNear = refTree.NearestPoint(q);

            var movedTree = new Polygon2dBoxTree(new Polygon2d(new[] { s.Apply2d(v0) }));
            Vector2d movedQ = s.Apply2d(q);
            double dist = movedTree.Distance(movedQ) / s.Scale;
            Vector2d near = s.Inverse2d(movedTree.NearestPoint(movedQ));

            Assert.True(MathUtil.IsFinite(dist) && near.IsFinite);
            if (s.IsExact) {
                Assert.Equal(Bits(refDist), Bits(dist));
                Assert.Equal(Bits(refNear.x), Bits(near.x));
                Assert.Equal(Bits(refNear.y), Bits(near.y));
            } else {
                double tol = 64.0 * s.Resolution(5.0);
                Assert.True(Math.Abs(dist - refDist) <= tol, $"{frameName}: dist {dist} vs {refDist}");
                Assert.True(near.Distance(refNear) <= tol, $"{frameName}: near {near} vs {refNear}");
            }
        }

        // ---- R62: CurveUtils2.SplitToTargetLength on empty polygon -------------------------------------------------

        [Fact]
        public void SplitToTargetLength_EmptyPolygon_ReturnsEmptyAndPreservesNullAndNonEmpty()
        {
            // Null still throws NullReferenceException.
            Assert.Throws<NullReferenceException>(() => CurveUtils2.SplitToTargetLength(null, 1.0));

            // Empty polygon returns a new empty polygon for every length value (positive, 0, -0, negative, NaN).
            foreach (double len in new[] { 1.0, 0.0, -0.0, -1.0, double.NaN, double.PositiveInfinity }) {
                var empty = new Polygon2d();
                Polygon2d res = CurveUtils2.SplitToTargetLength(empty, len);
                Assert.NotNull(res);
                Assert.NotSame(empty, res);
                Assert.Equal(0, res.VertexCount);
            }

            // 1-vertex polygon keeps its single vertex (kills VertexCount <= 1 mutant).
            var one = new Polygon2d(new[] { new Vector2d(1.5, -2.5) });
            Polygon2d oneRes = CurveUtils2.SplitToTargetLength(one, 1.0);
            Assert.Equal(1, oneRes.VertexCount);
            Assert.Equal(new Vector2d(1.5, -2.5), oneRes[0]);

            // Determinism & ordinary non-empty polygon stays bit-identical.
            Vector2d[] tri = { new Vector2d(0.0, 0.0), new Vector2d(2.0, 0.0), new Vector2d(0.0, 2.0) };
            Polygon2d r1 = CurveUtils2.SplitToTargetLength(new Polygon2d(tri), 1.0);
            Polygon2d r2 = CurveUtils2.SplitToTargetLength(new Polygon2d(tri), 1.0);
            Assert.Equal(7, r1.VertexCount);
            Assert.Equal(new Vector2d(0.0, 0.0), r1[0]);
            Assert.Equal(new Vector2d(1.0, 0.0), r1[1]);
            Assert.Equal(new Vector2d(2.0, 0.0), r1[2]);
            Assert.Equal(r1.VertexCount, r2.VertexCount);
            for (int i = 0; i < r1.VertexCount; ++i) {
                Assert.Equal(Bits(r1[i].x), Bits(r2[i].x));
                Assert.Equal(Bits(r1[i].y), Bits(r2[i].y));
            }
        }

        // ---- R62: CurveUtils2.LaplacianSmooth on empty list --------------------------------------------------------

        [Fact]
        public void LaplacianSmooth_EmptyList_IsNoOpAllModes_AndPreservesNonEmptyAndNull()
        {
            // Null still throws NullReferenceException.
            Assert.Throws<NullReferenceException>(() => CurveUtils2.LaplacianSmooth(null, 0.5, 1, false));

            foreach (bool isLoop in new[] { false, true }) {
                foreach (bool inPlace in new[] { false, true }) {
                    foreach (int iters in new[] { 0, 1, 5 }) {
                        var emptyList = new List<Vector2d>();
                        CurveUtils2.LaplacianSmooth(emptyList, 0.5, iters, isLoop, inPlace);
                        Assert.Empty(emptyList);

                        Vector2d[] emptyArr = Array.Empty<Vector2d>();
                        CurveUtils2.LaplacianSmooth(emptyArr, 0.5, iters, isLoop, inPlace);
                        Assert.Empty(emptyArr);
                    }
                }
            }

            // Ordinary non-empty open curves remain bit-identical and deterministic.
            Vector2d[] openSrc = {
                new Vector2d(0.0, 0.0), new Vector2d(1.0, 2.0), new Vector2d(2.0, 0.0), new Vector2d(3.0, 1.0)
            };
            var a = new List<Vector2d>(openSrc);
            var b = new List<Vector2d>(openSrc);
            CurveUtils2.LaplacianSmooth(a, 0.5, 2, is_loop: false, in_place: false);
            CurveUtils2.LaplacianSmooth(b, 0.5, 2, is_loop: false, in_place: false);
            Assert.Equal(openSrc[0], a[0]);
            Assert.Equal(openSrc[openSrc.Length - 1], a[a.Count - 1]);
            for (int i = 0; i < a.Count; ++i) {
                Assert.Equal(Bits(a[i].x), Bits(b[i].x));
                Assert.Equal(Bits(a[i].y), Bits(b[i].y));
            }
            // Verify interior actually moved (kills accidental early return for N > 0).
            Assert.NotEqual(openSrc[1], a[1]);

            // 2-vertex closed loop moves both vertices (kills N <= 2 mutant) in both out-of-place and in-place modes.
            var twoLoopOut = new List<Vector2d> { new Vector2d(0.0, 0.0), new Vector2d(2.0, 0.0) };
            CurveUtils2.LaplacianSmooth(twoLoopOut, 0.5, 1, is_loop: true, in_place: false);
            Assert.Equal(new Vector2d(1.0, 0.0), twoLoopOut[0]);
            Assert.Equal(new Vector2d(1.0, 0.0), twoLoopOut[1]);

            var twoLoopIn = new List<Vector2d> { new Vector2d(0.0, 0.0), new Vector2d(2.0, 0.0) };
            CurveUtils2.LaplacianSmooth(twoLoopIn, 0.5, 1, is_loop: true, in_place: true);
            Assert.Equal(new Vector2d(1.0, 0.0), twoLoopIn[0]);
            Assert.Equal(new Vector2d(1.5, 0.0), twoLoopIn[1]);

            // 1-vertex open and closed lists run cleanly; closed loop with NaN alpha still propagates NaN (kills N <= 1 mutant).
            var oneOpen = new List<Vector2d> { new Vector2d(1.25, -3.5) };
            CurveUtils2.LaplacianSmooth(oneOpen, 0.5, 3, is_loop: false, in_place: false);
            Assert.Equal(new Vector2d(1.25, -3.5), oneOpen[0]);

            var oneLoop = new List<Vector2d> { new Vector2d(1.25, -3.5) };
            CurveUtils2.LaplacianSmooth(oneLoop, 0.5, 3, is_loop: true, in_place: false);
            Assert.Equal(new Vector2d(1.25, -3.5), oneLoop[0]);

            var oneLoopNan = new List<Vector2d> { new Vector2d(1.25, -3.5) };
            CurveUtils2.LaplacianSmooth(oneLoopNan, double.NaN, 1, is_loop: true, in_place: false);
            Assert.True(double.IsNaN(oneLoopNan[0].x) && double.IsNaN(oneLoopNan[0].y));
        }

        [Theory]
        [MemberData(nameof(Similarity.Names2D), MemberType = typeof(Similarity))]
        public void LaplacianSmooth_OpenCurve_AllSimilarities2D(string frameName)
        {
            Similarity s = Similarity.ByName(frameName);
            Vector2d[] src = {
                new Vector2d(0.0, 0.0), new Vector2d(1.0, 2.0), new Vector2d(2.0, 0.5), new Vector2d(3.0, 1.5)
            };
            var baseline = new List<Vector2d>(src);
            CurveUtils2.LaplacianSmooth(baseline, 0.5, 3, is_loop: false, in_place: false);

            var moved = src.Select(s.Apply2d).ToList();
            CurveUtils2.LaplacianSmooth(moved, 0.5, 3, is_loop: false, in_place: false);

            double tol = 64.0 * s.Resolution(5.0);
            for (int i = 0; i < src.Length; ++i) {
                Vector2d back = s.Inverse2d(moved[i]);
                if (s.IsExact) {
                    Assert.Equal(Bits(baseline[i].x), Bits(back.x));
                    Assert.Equal(Bits(baseline[i].y), Bits(back.y));
                } else {
                    Assert.True(back.Distance(baseline[i]) <= tol, $"{frameName}[{i}]: {back} vs {baseline[i]}");
                }
            }
        }
    }
}
