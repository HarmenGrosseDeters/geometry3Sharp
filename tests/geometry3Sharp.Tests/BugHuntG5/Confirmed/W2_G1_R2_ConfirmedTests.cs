using System;
using g3;
using Xunit;

namespace g3.Tests.BugHuntG5.Confirmed
{
    public class W2_G1_R2_ConfirmedTests
    {
        private static bool IsFinite(double v)
        {
            return !double.IsNaN(v) && !double.IsInfinity(v);
        }

        private static bool IsFinite(Vector2d v)
        {
            return IsFinite(v.x) && IsFinite(v.y);
        }

        [Fact]
        public void IntrLine2Segment2_FarOrigin_PerpendicularCrossingAtOrigin_PointAndSymmetry()
        {
            Vector2d dir = new Vector2d(1.0, 1.0).Normalized;
            Line2d line = new Line2d(new Vector2d(-1e9, -1e9), dir);
            Vector2d a = new Vector2d(-4e-8, 4e-8);
            Vector2d b = new Vector2d(4e-8, -4e-8);

            IntrLine2Segment2 fwd = new IntrLine2Segment2(line, new Segment2d(a, b));
            Assert.True(fwd.Find());
            Assert.Equal(IntersectionResult.Intersects, fwd.Result);
            Assert.Equal(IntersectionType.Point, fwd.Type);
            Assert.Equal(1, fwd.Quantity);
            Assert.True(fwd.IsSimpleIntersection);
            Assert.True(fwd.Point.Distance(Vector2d.Zero) < 1e-12);

            IntrLine2Segment2 rev = new IntrLine2Segment2(line, new Segment2d(b, a));
            Assert.True(rev.Find());
            Assert.Equal(IntersectionType.Point, rev.Type);
            Assert.Equal(1, rev.Quantity);
            Assert.True(rev.Point.Distance(Vector2d.Zero) < 1e-12);
            Assert.True(fwd.Point.Distance(rev.Point) < 1e-12);
        }

        [Fact]
        public void IntrLine2Segment2_FarOrigin_ShallowCrossing_ParameterAndDGraph2RayHit()
        {
            Vector2d dir = new Vector2d(1.0, 1.0).Normalized;
            Vector2d perp = new Vector2d(-dir.y, dir.x);
            Line2d line = new Line2d(new Vector2d(-1e9, -1e9), dir);

            Vector2d a = -40.0 * dir + 4e-8 * perp;
            Vector2d b = 10.0 * dir - 1e-8 * perp;
            double expectedT = 2e9 * dir.x;

            IntrLine2Segment2 intr = new IntrLine2Segment2(line, new Segment2d(a, b));
            Assert.True(intr.Find());
            Assert.True(intr.IsSimpleIntersection);
            Assert.Equal(1, intr.Quantity);
            Assert.True(intr.Point.Distance(Vector2d.Zero) < 1e-3);
            Assert.True(Math.Abs(intr.Parameter - expectedT) < 1e-3);

            DGraph2 graph = new DGraph2();
            int v0 = graph.AppendVertex(a);
            int v1 = graph.AppendVertex(b);
            int eShallow = graph.AppendEdge(v0, v1);

            Vector2d c = -5.0 * dir - 2.0 * perp;
            Vector2d d = -5.0 * dir + 2.0 * perp;
            int v2 = graph.AppendVertex(c);
            int v3 = graph.AppendVertex(d);
            int eFront = graph.AppendEdge(v2, v3);

            Assert.NotEqual(eShallow, eFront);
            bool hit = DGraph2Util.FindRayIntersection(line.Origin, line.Direction, out int hitEid, out double hitT, graph);
            Assert.True(hit);
            Assert.Equal(eFront, hitEid);
            Assert.True(Math.Abs(hitT - (expectedT - 5.0)) < 1e-3);
        }

        [Fact]
        public void IntrLine2Segment2_TolerantRoute_DisjointParallelAtLargeOffset_ReturnsNoIntersection()
        {
            Line2d lineAtOrigin = new Line2d(Vector2d.Zero, Vector2d.AxisX);
            Line2d lineNearSeg = new Line2d(new Vector2d(1e9, 0.0), Vector2d.AxisX);
            Segment2d seg = new Segment2d(new Vector2d(1e9, 5.0), Vector2d.AxisX, 10.0);

            IntrLine2Segment2 intrFar = new IntrLine2Segment2(lineAtOrigin, seg)
            {
                IntervalThreshold = 1e-6
            };
            IntrLine2Segment2 intrNear = new IntrLine2Segment2(lineNearSeg, seg)
            {
                IntervalThreshold = 1e-6
            };

            Assert.False(intrNear.Find());
            Assert.False(intrFar.Find());
            Assert.Equal(IntersectionResult.NoIntersection, intrFar.Result);
            Assert.Equal(IntersectionType.Empty, intrFar.Type);
            Assert.Equal(0, intrFar.Quantity);
        }

        [Fact]
        public void IntrLine2Segment2_DefaultExactRoute_CollapsedSegmentOffParallelLine_ReturnsNoIntersection()
        {
            Line2d xAxis = new Line2d(Vector2d.Zero, Vector2d.AxisX);
            Segment2d zeroExtentOffLine = new Segment2d(new Vector2d(1e8, 0.5), Vector2d.AxisX, 0.0);
            IntrLine2Segment2 intrZero = new IntrLine2Segment2(xAxis, zeroExtentOffLine);
            Assert.False(intrZero.Find());
            Assert.Equal(IntersectionResult.NoIntersection, intrZero.Result);
            Assert.Equal(IntersectionType.Empty, intrZero.Type);
            Assert.Equal(0, intrZero.Quantity);

            Vector2d p0 = new Vector2d(1e8, 1e8);
            Vector2d p1 = new Vector2d(1e8 + 1.490116119384765625e-8, 1e8);
            Line2d parallelOff = new Line2d(new Vector2d(0.0, 1e8 + 0.5), Vector2d.AxisX);
            IntrLine2Segment2 intrCollapsed = new IntrLine2Segment2(parallelOff, new Segment2d(p0, p1));
            Assert.False(intrCollapsed.Find());
            Assert.Equal(IntersectionResult.NoIntersection, intrCollapsed.Result);
            Assert.Equal(IntersectionType.Empty, intrCollapsed.Type);
            Assert.Equal(0, intrCollapsed.Quantity);
        }

        [Fact]
        public void IntrLine2Segment2_TolerantRoute_FarOriginDisjointShallowSegment_ReturnsNoIntersection()
        {
            Vector2d dir = new Vector2d(0.6, 0.8);
            Line2d line = new Line2d(new Vector2d(-6e8, -8e8), dir);
            double angle = 2e-8;
            double c = Math.Cos(angle);
            double s = Math.Sin(angle);
            Vector2d segDir = new Vector2d(c * dir.x - s * dir.y, s * dir.x + c * dir.y).Normalized;
            Segment2d seg = new Segment2d(Vector2d.Zero, segDir, 1.0);

            IntrLine2Segment2 exact = new IntrLine2Segment2(line, seg);
            Assert.False(exact.Find());

            IntrLine2Segment2 tolerant = new IntrLine2Segment2(line, seg)
            {
                IntervalThreshold = 1e-12
            };
            Assert.False(tolerant.Find());
            Assert.Equal(IntersectionResult.NoIntersection, tolerant.Result);
            Assert.Equal(IntersectionType.Empty, tolerant.Type);
            Assert.Equal(0, tolerant.Quantity);
        }

        [Fact]
        public void IntrLine2Segment2_ReuseToInvalidQuery_ResetsQuantity()
        {
            Line2d line = new Line2d(Vector2d.Zero, Vector2d.AxisX);
            Segment2d hitSeg = new Segment2d(new Vector2d(2.0, -1.0), new Vector2d(2.0, 1.0));
            IntrLine2Segment2 intr = new IntrLine2Segment2(line, hitSeg);

            Assert.True(intr.Find());
            Assert.Equal(IntersectionResult.Intersects, intr.Result);
            Assert.Equal(1, intr.Quantity);

            intr.Segment = new Segment2d(new Vector2d(5.0, 5.0), new Vector2d(5.0, 5.0));
            Assert.False(intr.Find());
            Assert.Equal(IntersectionResult.InvalidQuery, intr.Result);
            Assert.Equal(IntersectionType.Empty, intr.Type);
            Assert.Equal(0, intr.Quantity);

            intr.Segment = hitSeg;
            Assert.True(intr.Find());
            Assert.Equal(1, intr.Quantity);

            intr.Line = new Line2d(new Vector2d(double.NaN, 0.0), Vector2d.AxisX);
            Assert.False(intr.Find());
            Assert.Equal(IntersectionResult.InvalidQuery, intr.Result);
            Assert.Equal(IntersectionType.Empty, intr.Type);
            Assert.Equal(0, intr.Quantity);
        }

        [Fact]
        public void IntrLine2Segment2_TolerantRoute_NonFiniteInputs_ReturnsInvalidQuery()
        {
            Line2d nanLine = new Line2d(new Vector2d(double.NaN, 0.0), Vector2d.AxisX);
            Segment2d parallelSeg = new Segment2d(new Vector2d(1.0, 0.0), Vector2d.AxisX, 1.0);
            IntrLine2Segment2 intr1 = new IntrLine2Segment2(nanLine, parallelSeg) { IntervalThreshold = 1e-6 };
            Assert.False(intr1.Find());
            Assert.Equal(IntersectionResult.InvalidQuery, intr1.Result);
            Assert.Equal(IntersectionType.Empty, intr1.Type);
            Assert.Equal(0, intr1.Quantity);

            Line2d validLine = new Line2d(Vector2d.Zero, Vector2d.AxisX);
            Segment2d nanCenterSeg = new Segment2d(new Vector2d(double.NaN, 0.0), Vector2d.AxisX, 1.0);
            IntrLine2Segment2 intr2 = new IntrLine2Segment2(validLine, nanCenterSeg) { IntervalThreshold = double.Epsilon };
            Assert.False(intr2.Find());
            Assert.Equal(IntersectionResult.InvalidQuery, intr2.Result);

            Line2d infLine = new Line2d(new Vector2d(double.PositiveInfinity, 0.0), Vector2d.AxisX);
            Segment2d infSeg = new Segment2d(new Vector2d(double.PositiveInfinity, 0.0), Vector2d.AxisX, 1.0);
            IntrLine2Segment2 intr3 = new IntrLine2Segment2(infLine, infSeg) { IntervalThreshold = 1e-6 };
            Assert.False(intr3.Find());
            Assert.Equal(IntersectionResult.InvalidQuery, intr3.Result);

            Segment2d nanExtentSeg = new Segment2d(Vector2d.Zero, Vector2d.AxisX, double.NaN);
            IntrLine2Segment2 intr4 = new IntrLine2Segment2(validLine, nanExtentSeg) { IntervalThreshold = 1e-6 };
            Assert.False(intr4.Find());
            Assert.Equal(IntersectionResult.InvalidQuery, intr4.Result);

            Segment2d infExtentCrossSeg = new Segment2d(new Vector2d(0.0, 10.0), Vector2d.AxisY, double.PositiveInfinity);
            IntrLine2Segment2 intr5 = new IntrLine2Segment2(validLine, infExtentCrossSeg) { IntervalThreshold = 1e-6 };
            Assert.False(intr5.Find());
            Assert.Equal(IntersectionResult.InvalidQuery, intr5.Result);

            Segment2d crossSeg = new Segment2d(new Vector2d(0.0, 0.0), Vector2d.AxisY, 1.0);
            IntrLine2Segment2 intr6 = new IntrLine2Segment2(nanLine, crossSeg) { IntervalThreshold = 1e-6 };
            Assert.False(intr6.Find());
            Assert.Equal(IntersectionResult.InvalidQuery, intr6.Result);
        }

        [Fact]
        public void IntrLine2Segment2_NaNThresholds_ReturnsInvalidQuery()
        {
            Line2d line = new Line2d(Vector2d.Zero, Vector2d.AxisX);
            Segment2d seg = new Segment2d(Vector2d.Zero, Vector2d.AxisY, 1.0);

            IntrLine2Segment2 intrNanInterval = new IntrLine2Segment2(line, seg)
            {
                IntervalThreshold = double.NaN
            };
            Assert.False(intrNanInterval.Find());
            Assert.Equal(IntersectionResult.InvalidQuery, intrNanInterval.Result);

            IntrLine2Segment2 intrNanDot = new IntrLine2Segment2(line, seg)
            {
                IntervalThreshold = 1e-6,
                DotThreshold = double.NaN
            };
            Assert.False(intrNanDot.Find());
            Assert.Equal(IntersectionResult.InvalidQuery, intrNanDot.Result);
        }

        [Fact]
        public void LineAndRaySphere_NonFiniteInputs_ReturnFalse()
        {
            Vector3d origin = Vector3d.Zero;
            Vector3d dir = Vector3d.AxisY;
            Vector3d center = Vector3d.Zero;

            Assert.False(IntersectionUtil.LineSphereTest(ref origin, ref dir, ref center, double.NaN));
            LinearIntersection lsNanRad = IntersectionUtil.LineSphere(ref origin, ref dir, ref center, double.NaN);
            Assert.False(lsNanRad.intersects);
            Assert.Equal(0, lsNanRad.numIntersections);

            LinearIntersection rsNanRad = IntersectionUtil.RaySphere(ref origin, ref dir, ref center, double.NaN);
            Assert.False(rsNanRad.intersects);
            Assert.Equal(0, rsNanRad.numIntersections);

            Vector3d nanOrigin = new Vector3d(double.NaN, 0.0, 0.0);
            LinearIntersection lsNanOrigin = IntersectionUtil.LineSphere(ref nanOrigin, ref dir, ref center, 1.0);
            Assert.False(lsNanOrigin.intersects);
            Assert.Equal(0, lsNanOrigin.numIntersections);

            LinearIntersection rsNanOrigin = IntersectionUtil.RaySphere(ref nanOrigin, ref dir, ref center, 1.0);
            Assert.False(rsNanOrigin.intersects);
            Assert.Equal(0, rsNanOrigin.numIntersections);

            Vector3d infOrigin = new Vector3d(double.PositiveInfinity, 0.0, 0.0);
            Vector3d negX = new Vector3d(-1.0, 0.0, 0.0);
            LinearIntersection lsInf = IntersectionUtil.LineSphere(ref infOrigin, ref negX, ref center, 1.0);
            Assert.False(lsInf.intersects);
            Assert.Equal(0, lsInf.numIntersections);

            LinearIntersection rsInf = IntersectionUtil.RaySphere(ref infOrigin, ref negX, ref center, 1.0);
            Assert.False(rsInf.intersects);
            Assert.Equal(0, rsInf.numIntersections);

            Vector3d nanDir = new Vector3d(double.NaN, 0.0, 0.0);
            Assert.False(IntersectionUtil.LineSphereTest(ref origin, ref nanDir, ref center, 1.0));
            Assert.False(IntersectionUtil.RaySphereTest(ref origin, ref nanDir, ref center, 1.0));
        }

        [Fact]
        public void LineAndRaySphere_FarOriginAndSmallRadius_NoFalseHits()
        {
            Vector3d center = Vector3d.Zero;
            Vector3d dir = Vector3d.AxisX;

            Vector3d farMissOrigin = new Vector3d(-1e9, 5.0, 0.0);
            Assert.False(IntersectionUtil.LineSphereTest(ref farMissOrigin, ref dir, ref center, 1.0));
            Assert.False(IntersectionUtil.LineSphere(ref farMissOrigin, ref dir, ref center, 1.0).intersects);
            Assert.False(IntersectionUtil.RaySphereTest(ref farMissOrigin, ref dir, ref center, 1.0));
            Assert.False(IntersectionUtil.RaySphere(ref farMissOrigin, ref dir, ref center, 1.0).intersects);

            Vector3d smallMissOrigin = new Vector3d(-1.0, 5e-9, 0.0);
            Assert.False(IntersectionUtil.LineSphereTest(ref smallMissOrigin, ref dir, ref center, 1e-9));
            Assert.False(IntersectionUtil.LineSphere(ref smallMissOrigin, ref dir, ref center, 1e-9).intersects);
            Assert.False(IntersectionUtil.RaySphereTest(ref smallMissOrigin, ref dir, ref center, 1e-9));
            Assert.False(IntersectionUtil.RaySphere(ref smallMissOrigin, ref dir, ref center, 1e-9).intersects);
        }

        [Fact]
        public void LineAndRaySphere_FarOriginAndSmallRadius_NoFalseMissesAndAccurateRoots()
        {
            Vector3d center = Vector3d.Zero;
            Vector3d diagDir = new Vector3d(1.0, 1.0, 0.0).Normalized;

            Vector3d farCenterOrigin = -1e9 * diagDir;
            Assert.True(IntersectionUtil.LineSphereTest(ref farCenterOrigin, ref diagDir, ref center, 7.0));
            Assert.True(IntersectionUtil.RaySphereTest(ref farCenterOrigin, ref diagDir, ref center, 7.0));
            LinearIntersection farRes = IntersectionUtil.RaySphere(ref farCenterOrigin, ref diagDir, ref center, 7.0);
            Assert.True(farRes.intersects);
            Assert.Equal(2, farRes.numIntersections);
            Assert.True(Math.Abs(farRes.parameter.a - (1e9 - 7.0)) < 1e-3);
            Assert.True(Math.Abs(farRes.parameter.b - (1e9 + 7.0)) < 1e-3);

            Vector3d unitDistOrigin = -1.0 * diagDir;
            Assert.True(IntersectionUtil.LineSphereTest(ref unitDistOrigin, ref diagDir, ref center, 1e-9));
            Assert.True(IntersectionUtil.RaySphereTest(ref unitDistOrigin, ref diagDir, ref center, 1e-9));
            LinearIntersection tinyRes = IntersectionUtil.RaySphere(ref unitDistOrigin, ref diagDir, ref center, 1e-9);
            Assert.True(tinyRes.intersects);
            Assert.Equal(2, tinyRes.numIntersections);

            Vector3d origin1e8 = new Vector3d(-1e8, 0.0, 0.0);
            Vector3d dirX = Vector3d.AxisX;
            LinearIntersection midRes = IntersectionUtil.LineSphere(ref origin1e8, ref dirX, ref center, 0.5);
            Assert.True(midRes.intersects);
            Assert.Equal(2, midRes.numIntersections);
            Assert.True(Math.Abs(midRes.parameter.a - (1e8 - 0.5)) < 1e-4);
            Assert.True(Math.Abs(midRes.parameter.b - (1e8 + 0.5)) < 1e-4);
        }

        [Fact]
        public void LineAndRaySphere_BruteForceProjectionOracle_FixedSeed()
        {
            Random rng = new Random(20261226);
            double[] distScales = new double[] { 10.0, 1e4, 1e8 };

            for (int trial = 0; trial < 200; trial++)
            {
                double distScale = distScales[trial % distScales.Length];
                double radius = 0.5 + rng.NextDouble() * 5.0;
                Vector3d center = new Vector3d(
                    (rng.NextDouble() - 0.5) * 100.0,
                    (rng.NextDouble() - 0.5) * 100.0,
                    (rng.NextDouble() - 0.5) * 100.0);

                Vector3d dir = new Vector3d(
                    rng.NextDouble() - 0.5,
                    rng.NextDouble() - 0.5,
                    rng.NextDouble() - 0.5);
                if (dir.Length < 1e-3)
                    continue;
                dir = dir.Normalized;

                Vector3d perp = dir.Cross(Math.Abs(dir.x) < 0.9 ? Vector3d.AxisX : Vector3d.AxisY).Normalized;
                double signedAlong = (rng.NextDouble() - 0.3) * distScale;
                double offset = rng.NextDouble() * 2.0 * radius;
                if (Math.Abs(offset - radius) < 0.05 * radius)
                    continue;

                Vector3d origin = center - signedAlong * dir + offset * perp;
                double halfChord = offset < radius ? Math.Sqrt(radius * radius - offset * offset) : 0.0;
                bool expectedLineHit = offset < radius;
                double t0 = signedAlong - halfChord;
                double t1 = signedAlong + halfChord;
                if (expectedLineHit && (Math.Abs(t0) < 1e-3 || Math.Abs(t1) < 1e-3))
                    continue;
                bool expectedRayHit = expectedLineHit && (t1 > 0.0);

                bool lsTest = IntersectionUtil.LineSphereTest(ref origin, ref dir, ref center, radius);
                LinearIntersection ls = IntersectionUtil.LineSphere(ref origin, ref dir, ref center, radius);
                bool rsTest = IntersectionUtil.RaySphereTest(ref origin, ref dir, ref center, radius);
                LinearIntersection rs = IntersectionUtil.RaySphere(ref origin, ref dir, ref center, radius);

                Assert.Equal(expectedLineHit, lsTest);
                Assert.Equal(expectedLineHit, ls.intersects);
                Assert.Equal(expectedRayHit, rsTest);
                Assert.Equal(expectedRayHit, rs.intersects);
            }
        }
    }
}
