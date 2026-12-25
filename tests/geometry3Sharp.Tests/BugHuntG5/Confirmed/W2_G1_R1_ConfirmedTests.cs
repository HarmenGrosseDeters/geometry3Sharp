using System;
using Xunit;
using g3;

namespace g3.Tests.BugHuntG5.Confirmed
{
    public class W2_G1_R1_ConfirmedTests
    {
        private static bool IsFinite(double v)
        {
            return !double.IsNaN(v) && !double.IsInfinity(v);
        }

        [Fact]
        public void IntrLine2Segment2_FarOriginShallowCrossing_PointAndParameterMatchExactCrossing()
        {
            Vector2d d = new Vector2d(MathUtil.SqrtTwoInv, MathUtil.SqrtTwoInv);
            Line2d farLine = new Line2d(new Vector2d(-1e9, -1e9), d);
            Line2d nearLine = new Line2d(Vector2d.Zero, d);
            Vector2d a = new Vector2d(-10.0, -10.0 + 2e-8);
            Vector2d b = new Vector2d(10.0, 10.0 - 2e-8);
            Segment2d seg = new Segment2d(a, b);
            Segment2d segRev = new Segment2d(b, a);

            IntrLine2Segment2 intrFar = new IntrLine2Segment2(farLine, seg);
            Assert.True(intrFar.Find());
            Assert.Equal(IntersectionResult.Intersects, intrFar.Result);
            Assert.Equal(IntersectionType.Point, intrFar.Type);
            Assert.Equal(1, intrFar.Quantity);
            Assert.True(intrFar.IsSimpleIntersection);

            double expectedT = 2e9 * MathUtil.SqrtTwoInv;
            Assert.True(intrFar.Point.Distance(Vector2d.Zero) < 1e-4,
                "Expected crossing near (0,0), got (" + intrFar.Point.x + ", " + intrFar.Point.y + ")");
            Assert.True(Math.Abs(intrFar.Parameter - expectedT) < 1e-3,
                "Expected parameter near " + expectedT + ", got " + intrFar.Parameter);

            IntrLine2Segment2 intrNear = new IntrLine2Segment2(nearLine, seg);
            Assert.True(intrNear.Find());
            Assert.True(intrFar.Point.Distance(intrNear.Point) < 1e-4);

            IntrLine2Segment2 intrRev = new IntrLine2Segment2(farLine, segRev);
            Assert.True(intrRev.Find());
            Assert.True(intrFar.Point.Distance(intrRev.Point) < 1e-4);
        }

        [Fact]
        public void IntrLine2Segment2_FarOriginPerpendicularSmallSegment_PointMatchesExactCrossing()
        {
            Vector2d d = new Vector2d(MathUtil.SqrtTwoInv, MathUtil.SqrtTwoInv);
            Line2d line = new Line2d(new Vector2d(-1e9, -1e9), d);
            Segment2d seg = new Segment2d(new Vector2d(-3e-8, 3e-8), new Vector2d(3e-8, -3e-8));

            IntrLine2Segment2 intr = new IntrLine2Segment2(line, seg);
            Assert.True(intr.Find());
            Assert.True(intr.IsSimpleIntersection);
            Assert.True(intr.Point.Distance(Vector2d.Zero) < 1e-10,
                "Expected crossing near (0,0), got (" + intr.Point.x + ", " + intr.Point.y + ")");
        }

        [Fact]
        public void DGraph2Util_FindRayIntersection_FarOriginSelectsCloserEdge()
        {
            DGraph2 graph = new DGraph2();
            int v0 = graph.AppendVertex(new Vector2d(-10.0, -10.0 + 2e-8));
            int v1 = graph.AppendVertex(new Vector2d(10.0, 10.0 - 2e-8));
            int eidFar = graph.AppendEdge(v0, v1);

            int v2 = graph.AppendVertex(new Vector2d(-5.0, -4.0));
            int v3 = graph.AppendVertex(new Vector2d(-4.0, -5.0));
            int eidNear = graph.AppendEdge(v2, v3);

            Vector2d origin = new Vector2d(-1e9, -1e9);
            Vector2d dir = new Vector2d(MathUtil.SqrtTwoInv, MathUtil.SqrtTwoInv);

            int hitEid;
            double hitT;
            bool hit = DGraph2Util.FindRayIntersection(origin, dir, out hitEid, out hitT, graph);

            Assert.True(hit);
            Assert.NotEqual(eidFar, hitEid);
            Assert.Equal(eidNear, hitEid);
            double expectedT = (1e9 - 4.5) * Math.Sqrt(2.0);
            Assert.True(Math.Abs(hitT - expectedT) < 1e-4,
                "Expected hitT near " + expectedT + ", got " + hitT);
        }

        [Fact]
        public void IntrLine2Segment2_ParallelSeparatedAtLargeDistance_DoesNotReportCollinear()
        {
            Line2d line = new Line2d(Vector2d.Zero, Vector2d.AxisX);

            Segment2d segWide = new Segment2d(new Vector2d(1e9, 5.0), Vector2d.AxisX, 1.0);
            IntrLine2Segment2 intrTol = new IntrLine2Segment2(line, segWide);
            intrTol.IntervalThreshold = 1e-6;
            Assert.False(intrTol.Find());
            Assert.Equal(IntersectionResult.NoIntersection, intrTol.Result);
            Assert.Equal(IntersectionType.Empty, intrTol.Type);
            Assert.Equal(0, intrTol.Quantity);

            Segment2d segCollapsed = new Segment2d(new Vector2d(1e9, 5.0), Vector2d.AxisX, 2e-8);
            IntrLine2Segment2 intrExact = new IntrLine2Segment2(line, segCollapsed);
            Assert.False(intrExact.Find());
            Assert.Equal(IntersectionResult.NoIntersection, intrExact.Result);
            Assert.Equal(IntersectionType.Empty, intrExact.Type);
            Assert.Equal(0, intrExact.Quantity);

            Segment2d segClose = new Segment2d(new Vector2d(0.0, 1e-6), Vector2d.AxisX, 1.0);
            IntrLine2Segment2 intrOriginA = new IntrLine2Segment2(new Line2d(Vector2d.Zero, Vector2d.AxisX), segClose);
            intrOriginA.IntervalThreshold = 1e-9;
            IntrLine2Segment2 intrOriginB = new IntrLine2Segment2(new Line2d(new Vector2d(-1e3, 0.0), Vector2d.AxisX), segClose);
            intrOriginB.IntervalThreshold = 1e-9;
            Assert.False(intrOriginA.Find());
            Assert.False(intrOriginB.Find());
        }

        [Fact]
        public void IntrLine2Segment2_ZeroExtentPointSegmentOnLine_ReportsPointNotInfiniteSegment()
        {
            Line2d line = new Line2d(Vector2d.Zero, Vector2d.AxisX);
            Vector2d pt = new Vector2d(3.0, 0.0);

            IntrLine2Segment2 intrPerp = new IntrLine2Segment2(line, new Segment2d(pt, Vector2d.AxisY, 0.0));
            Assert.True(intrPerp.Find());
            Assert.Equal(IntersectionType.Point, intrPerp.Type);
            Assert.Equal(1, intrPerp.Quantity);
            Assert.True(intrPerp.Point.Distance(pt) < 1e-12);

            IntrLine2Segment2 intrParallel = new IntrLine2Segment2(line, new Segment2d(pt, Vector2d.AxisX, 0.0));
            Assert.True(intrParallel.Find());
            Assert.Equal(IntersectionType.Point, intrParallel.Type);
            Assert.Equal(1, intrParallel.Quantity);
            Assert.True(intrParallel.IsSimpleIntersection);
            Assert.True(intrParallel.Point.Distance(pt) < 1e-12);
            Assert.True(Math.Abs(intrParallel.Parameter - 3.0) < 1e-12);
        }

        [Fact]
        public void IntrLine2Segment2_ReuseAfterHit_InvalidQueryResetsQuantityToZero()
        {
            Line2d line = new Line2d(Vector2d.Zero, Vector2d.AxisX);
            Segment2d crossing = new Segment2d(new Vector2d(2.0, -1.0), new Vector2d(2.0, 1.0));
            IntrLine2Segment2 intr = new IntrLine2Segment2(line, crossing);

            Assert.True(intr.Find());
            Assert.Equal(1, intr.Quantity);

            intr.Segment = new Segment2d(new Vector2d(5.0, 5.0), new Vector2d(5.0, 5.0));
            Assert.False(intr.Find());
            Assert.Equal(IntersectionResult.InvalidQuery, intr.Result);
            Assert.Equal(IntersectionType.Empty, intr.Type);
            Assert.Equal(0, intr.Quantity);

            intr.Segment = new Segment2d(new Vector2d(1.0, 0.0), new Vector2d(3.0, 0.0));
            Assert.True(intr.Find());
            Assert.Equal(int.MaxValue, intr.Quantity);

            intr.Line = new Line2d(new Vector2d(double.NaN, 0.0), Vector2d.AxisX);
            Assert.False(intr.Find());
            Assert.Equal(IntersectionResult.InvalidQuery, intr.Result);
            Assert.Equal(IntersectionType.Empty, intr.Type);
            Assert.Equal(0, intr.Quantity);
        }

        [Fact]
        public void IntrLine2Segment2_NonFiniteInputsWithPositiveIntervalThreshold_ReturnInvalidQuery()
        {
            Line2d lineX = new Line2d(Vector2d.Zero, Vector2d.AxisX);

            IntrLine2Segment2 intrInfExt = new IntrLine2Segment2(
                lineX, new Segment2d(new Vector2d(0.0, 5.0), Vector2d.AxisY, double.PositiveInfinity));
            intrInfExt.IntervalThreshold = 1e-6;
            Assert.False(intrInfExt.Find());
            Assert.Equal(IntersectionResult.InvalidQuery, intrInfExt.Result);

            IntrLine2Segment2 intrNanExtCollinear = new IntrLine2Segment2(
                lineX, new Segment2d(Vector2d.Zero, Vector2d.AxisX, double.NaN));
            intrNanExtCollinear.IntervalThreshold = 1e-6;
            Assert.False(intrNanExtCollinear.Find());
            Assert.Equal(IntersectionResult.InvalidQuery, intrNanExtCollinear.Result);

            IntrLine2Segment2 intrNanOrigin = new IntrLine2Segment2(
                new Line2d(new Vector2d(double.NaN, 0.0), Vector2d.AxisX),
                new Segment2d(new Vector2d(0.0, -1.0), new Vector2d(0.0, 1.0)));
            intrNanOrigin.IntervalThreshold = 1e-6;
            Assert.False(intrNanOrigin.Find());
            Assert.Equal(IntersectionResult.InvalidQuery, intrNanOrigin.Result);

            IntrLine2Segment2 intrInfCenter = new IntrLine2Segment2(
                lineX, new Segment2d(new Vector2d(double.PositiveInfinity, 0.0), Vector2d.AxisY, 1.0));
            intrInfCenter.IntervalThreshold = 1e-6;
            Assert.False(intrInfCenter.Find());
            Assert.Equal(IntersectionResult.InvalidQuery, intrInfCenter.Result);
        }

        [Fact]
        public void IntrLine2Segment2_NonFiniteThresholds_ReturnInvalidQuery()
        {
            Line2d lineX = new Line2d(Vector2d.Zero, Vector2d.AxisX);
            Segment2d crossing = new Segment2d(new Vector2d(1.0, -1.0), new Vector2d(1.0, 1.0));
            Segment2d disjoint = new Segment2d(new Vector2d(1.0, 5.0), new Vector2d(1.0, 7.0));

            IntrLine2Segment2 intrNanInterval = new IntrLine2Segment2(lineX, crossing);
            intrNanInterval.IntervalThreshold = double.NaN;
            Assert.False(intrNanInterval.Find());
            Assert.Equal(IntersectionResult.InvalidQuery, intrNanInterval.Result);

            IntrLine2Segment2 intrInfInterval = new IntrLine2Segment2(lineX, disjoint);
            intrInfInterval.IntervalThreshold = double.PositiveInfinity;
            Assert.False(intrInfInterval.Find());
            Assert.Equal(IntersectionResult.InvalidQuery, intrInfInterval.Result);

            IntrLine2Segment2 intrNanDot = new IntrLine2Segment2(lineX, crossing);
            intrNanDot.IntervalThreshold = 1e-6;
            intrNanDot.DotThreshold = double.NaN;
            Assert.False(intrNanDot.Find());
            Assert.Equal(IntersectionResult.InvalidQuery, intrNanDot.Result);

            IntrLine2Segment2 intrInfDot = new IntrLine2Segment2(lineX, disjoint);
            intrInfDot.IntervalThreshold = 1e-6;
            intrInfDot.DotThreshold = double.PositiveInfinity;
            Assert.False(intrInfDot.Find());
            Assert.Equal(IntersectionResult.InvalidQuery, intrInfDot.Result);
        }

        [Fact]
        public void IntersectionUtil_LineAndRaySphere_NonFiniteInputs_ReturnFalseAndAgreeWithTest()
        {
            Vector3d[] origins = new Vector3d[] {
                new Vector3d(double.NaN, 0.0, 0.0),
                new Vector3d(-5.0, 0.0, 0.0),
                new Vector3d(0.0, 0.0, 0.0),
                new Vector3d(-5.0, 0.0, 0.0),
                new Vector3d(-5.0, 0.0, 0.0),
                new Vector3d(double.PositiveInfinity, 0.0, 0.0),
                new Vector3d(0.0, 0.0, 0.0)
            };
            Vector3d[] dirs = new Vector3d[] {
                Vector3d.AxisX,
                new Vector3d(double.NaN, 0.0, 0.0),
                new Vector3d(double.NaN, double.NaN, double.NaN),
                Vector3d.AxisX,
                Vector3d.AxisX,
                Vector3d.AxisY,
                Vector3d.AxisX
            };
            Vector3d[] centers = new Vector3d[] {
                Vector3d.Zero,
                Vector3d.Zero,
                Vector3d.Zero,
                new Vector3d(double.NaN, 0.0, 0.0),
                Vector3d.Zero,
                Vector3d.Zero,
                Vector3d.Zero
            };
            double[] radii = new double[] {
                1.0,
                1.0,
                2.0,
                1.0,
                double.NaN,
                1.0,
                double.PositiveInfinity
            };

            for (int i = 0; i < origins.Length; ++i) {
                Vector3d o = origins[i];
                Vector3d d = dirs[i];
                Vector3d c = centers[i];
                double r = radii[i];

                bool lt = IntersectionUtil.LineSphereTest(ref o, ref d, ref c, r);
                LinearIntersection ls = IntersectionUtil.LineSphere(ref o, ref d, ref c, r);
                bool rt = IntersectionUtil.RaySphereTest(ref o, ref d, ref c, r);
                LinearIntersection rs = IntersectionUtil.RaySphere(ref o, ref d, ref c, r);

                Assert.False(lt);
                Assert.False(ls.intersects);
                Assert.Equal(0, ls.numIntersections);
                Assert.Equal(lt, ls.intersects);

                Assert.False(rt);
                Assert.False(rs.intersects);
                Assert.Equal(0, rs.numIntersections);
                Assert.Equal(rt, rs.intersects);
            }
        }

        [Fact]
        public void IntersectionUtil_LineAndRaySphere_DistantOriginAndSmallRadius_NoCatastrophicCancellation()
        {
            Vector3d center = Vector3d.Zero;
            Vector3d dirX = Vector3d.AxisX;

            Vector3d farMissOrigin = new Vector3d(-1e9, 7.0, 0.0);
            Assert.False(IntersectionUtil.LineSphereTest(ref farMissOrigin, ref dirX, ref center, 1.0));
            Assert.False(IntersectionUtil.LineSphere(ref farMissOrigin, ref dirX, ref center, 1.0).intersects);
            Assert.False(IntersectionUtil.RaySphereTest(ref farMissOrigin, ref dirX, ref center, 1.0));
            Assert.False(IntersectionUtil.RaySphere(ref farMissOrigin, ref dirX, ref center, 1.0).intersects);

            Vector3d farCenterHitOrigin = new Vector3d(-1e9, 0.0, 0.0);
            LinearIntersection farLineHit = IntersectionUtil.LineSphere(ref farCenterHitOrigin, ref dirX, ref center, 5.0);
            Assert.True(farLineHit.intersects);
            Assert.Equal(2, farLineHit.numIntersections);
            Assert.True(Math.Abs(farLineHit.parameter.a - (1e9 - 5.0)) < 1e-3);
            Assert.True(Math.Abs(farLineHit.parameter.b - (1e9 + 5.0)) < 1e-3);

            LinearIntersection farRayHit = IntersectionUtil.RaySphere(ref farCenterHitOrigin, ref dirX, ref center, 5.0);
            Assert.True(farRayHit.intersects);
            Assert.Equal(2, farRayHit.numIntersections);
            Assert.True(Math.Abs(farRayHit.parameter.a - (1e9 - 5.0)) < 1e-3);
            Assert.True(Math.Abs(farRayHit.parameter.b - (1e9 + 5.0)) < 1e-3);

            Vector3d obliqueDir = new Vector3d(2.0, 3.0, 6.0).Normalized;
            Vector3d obliqueOrigin = -1e9 * obliqueDir;
            Assert.True(IntersectionUtil.LineSphereTest(ref obliqueOrigin, ref obliqueDir, ref center, 5.0));
            Assert.True(IntersectionUtil.LineSphere(ref obliqueOrigin, ref obliqueDir, ref center, 5.0).intersects);
            Assert.True(IntersectionUtil.RaySphereTest(ref obliqueOrigin, ref obliqueDir, ref center, 5.0));
            Assert.True(IntersectionUtil.RaySphere(ref obliqueOrigin, ref obliqueDir, ref center, 5.0).intersects);

            Vector3d smallMissOrigin = new Vector3d(-1.0, 1e-8, 0.0);
            Assert.False(IntersectionUtil.LineSphereTest(ref smallMissOrigin, ref dirX, ref center, 1e-9));
            Assert.False(IntersectionUtil.LineSphere(ref smallMissOrigin, ref dirX, ref center, 1e-9).intersects);
            Assert.False(IntersectionUtil.RaySphereTest(ref smallMissOrigin, ref dirX, ref center, 1e-9));
            Assert.False(IntersectionUtil.RaySphere(ref smallMissOrigin, ref dirX, ref center, 1e-9).intersects);

            Vector3d diagDir = new Vector3d(1.0, 1.0, 0.0).Normalized;
            Vector3d smallHitOrigin = -1.0 * diagDir;
            Assert.True(IntersectionUtil.LineSphereTest(ref smallHitOrigin, ref diagDir, ref center, 1e-9));
            Assert.True(IntersectionUtil.LineSphere(ref smallHitOrigin, ref diagDir, ref center, 1e-9).intersects);
            Assert.True(IntersectionUtil.RaySphereTest(ref smallHitOrigin, ref diagDir, ref center, 1e-9));
            Assert.True(IntersectionUtil.RaySphere(ref smallHitOrigin, ref diagDir, ref center, 1e-9).intersects);
        }
    }
}
