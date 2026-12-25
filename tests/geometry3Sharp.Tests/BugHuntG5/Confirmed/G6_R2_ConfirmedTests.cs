using System;
using Xunit;
using g3;

namespace g3.Tests.BugHuntG5.Confirmed
{
    public class G6_R2_ConfirmedTests
    {
        private static bool IsFiniteDouble(double v)
        {
            return !double.IsNaN(v) && !double.IsInfinity(v);
        }

        [Fact]
        public void LineTriangle_ShallowInteriorIntersection()
        {
            Triangle3d tri = new Triangle3d(
                new Vector3d(0.0, 0.0, 0.0),
                new Vector3d(1e6, 0.0, 0.0),
                new Vector3d(0.0, 1e6, 0.0));
            Vector3d hit = new Vector3d(3e5, 3e5, 0.0);
            Vector3d dir = new Vector3d(1.0, 0.0, 5e-9).Normalized;
            Line3d line = new Line3d(hit, dir);

            DistLine3Triangle3 q = new DistLine3Triangle3(line, tri).Compute();

            Assert.True(q.Get() < 1e-6);
            Assert.True(q.LineClosest.Distance(hit) < 1e-3);
            Assert.True(q.TriangleClosest.Distance(hit) < 1e-3);
        }

        [Fact]
        public void LineTriangle_CollinearVerticesDistantLine()
        {
            Triangle3d tri = new Triangle3d(
                new Vector3d(0.0, 0.0, 0.0),
                new Vector3d(0.1, 0.2, 0.3),
                new Vector3d(0.3, 0.6, 0.9));
            Line3d line = new Line3d(
                new Vector3d(10.0, 20.0, 30.0),
                new Vector3d(1.0, 0.0, 0.0));

            DistLine3Triangle3 q = new DistLine3Triangle3(line, tri).Compute();
            double expected = Math.Sqrt(19.4 * 19.4 + 29.1 * 29.1);

            Assert.True(Math.Abs(q.Get() - expected) < 1e-9);
            Assert.True(Math.Abs(q.LineClosest.Distance(q.TriangleClosest) - q.Get()) < 1e-9);
        }

        [Fact]
        public void LineTriangle_LargeScaleInteriorIntersection()
        {
            double s = 1e78;
            Triangle3d tri = new Triangle3d(
                new Vector3d(0.0, 0.0, 0.0),
                new Vector3d(s, 0.0, 0.0),
                new Vector3d(0.0, s, 0.0));
            Vector3d hit = new Vector3d(0.3 * s, 0.3 * s, 0.0);
            Line3d line = new Line3d(hit, new Vector3d(0.0, 0.0, 1.0));

            DistLine3Triangle3 q = new DistLine3Triangle3(line, tri).Compute();

            Assert.True(q.Get() <= 1e-10 * s);
            Assert.True(q.TriangleClosest.Distance(hit) <= 1e-10 * s);
        }

        [Fact]
        public void LineTriangle_SmallScaleInteriorIntersection()
        {
            double s = 1e-82;
            Triangle3d tri = new Triangle3d(
                new Vector3d(0.0, 0.0, 0.0),
                new Vector3d(s, 0.0, 0.0),
                new Vector3d(0.0, s, 0.0));
            Vector3d hit = new Vector3d(0.3 * s, 0.3 * s, 0.0);
            Line3d line = new Line3d(hit, new Vector3d(0.0, 0.0, 1.0));

            DistLine3Triangle3 q = new DistLine3Triangle3(line, tri).Compute();

            Assert.True(q.Get() <= 1e-10 * s);
            Assert.True(IsFiniteDouble(q.TriangleBaryCoords.x));
            Assert.True(IsFiniteDouble(q.TriangleBaryCoords.y));
            Assert.True(IsFiniteDouble(q.TriangleBaryCoords.z));
        }

        [Fact]
        public void LineTriangle_DuplicateVerticesBarycentricCoords()
        {
            Triangle3d triA = new Triangle3d(
                new Vector3d(0.0, 0.0, 0.0),
                new Vector3d(1.0, 0.0, 0.0),
                new Vector3d(0.0, 0.0, 0.0));
            Triangle3d triB = new Triangle3d(
                new Vector3d(0.0, 0.0, 0.0),
                new Vector3d(0.0, 0.0, 0.0),
                new Vector3d(1.0, 0.0, 0.0));
            Line3d line = new Line3d(
                new Vector3d(-1.0, 0.0, 0.0),
                new Vector3d(0.0, 0.0, 1.0));

            DistLine3Triangle3 qA = new DistLine3Triangle3(line, triA).Compute();
            DistLine3Triangle3 qB = new DistLine3Triangle3(line, triB).Compute();

            Assert.True(Math.Abs(qA.Get() - 1.0) < 1e-12);
            Assert.True(Math.Abs(qB.Get() - 1.0) < 1e-12);
            Assert.True(IsFiniteDouble(qA.TriangleBaryCoords.x));
            Assert.True(IsFiniteDouble(qA.TriangleBaryCoords.y));
            Assert.True(IsFiniteDouble(qA.TriangleBaryCoords.z));
            double sumA = qA.TriangleBaryCoords.x + qA.TriangleBaryCoords.y + qA.TriangleBaryCoords.z;
            Assert.True(Math.Abs(sumA - 1.0) < 1e-12);
        }

        [Fact]
        public void LineTriangle_SubEpsilonEdgesDisjointLine()
        {
            double s = 1e-17;
            Triangle3d tri = new Triangle3d(
                new Vector3d(0.0, 0.0, 0.0),
                new Vector3d(s, 0.0, 0.0),
                new Vector3d(0.0, s, 0.0));
            Line3d line = new Line3d(
                new Vector3d(0.0, 0.0, 1.0),
                new Vector3d(1.0, 0.0, 0.0));

            DistLine3Triangle3 q = new DistLine3Triangle3(line, tri).Compute();

            Assert.True(Math.Abs(q.Get() - 1.0) < 1e-12);
            Assert.True(IsFiniteDouble(q.TriangleBaryCoords.x));
            Assert.True(IsFiniteDouble(q.TriangleBaryCoords.y));
            Assert.True(IsFiniteDouble(q.TriangleBaryCoords.z));
            double sum = q.TriangleBaryCoords.x + q.TriangleBaryCoords.y + q.TriangleBaryCoords.z;
            Assert.True(Math.Abs(sum - 1.0) < 1e-12);
        }

        [Fact]
        public void LineTriangle_ReuseWithLargeSeparation()
        {
            Triangle3d tri = new Triangle3d(
                new Vector3d(0.0, 0.0, 0.0),
                new Vector3d(1.0, 0.0, 0.0),
                new Vector3d(0.0, 1.0, 0.0));
            Line3d nearLine = new Line3d(
                new Vector3d(0.0, 0.0, 5.0),
                new Vector3d(1.0, 0.0, 0.0));
            Line3d farLine = new Line3d(
                new Vector3d(0.0, 0.0, 1e160),
                new Vector3d(1.0, 0.0, 0.0));

            DistLine3Triangle3 q = new DistLine3Triangle3(nearLine, tri).Compute();
            Assert.True(Math.Abs(q.Get() - 5.0) < 1e-12);

            q.Line = farLine;
            q.Compute();

            Assert.True(double.IsPositiveInfinity(q.DistanceSquared));
            Assert.True(q.LineClosest.z > 1e159);
        }

        [Fact]
        public void SegmentTriangle_ShallowInteriorIntersection()
        {
            Triangle3d tri = new Triangle3d(
                new Vector3d(0.0, 0.0, 0.0),
                new Vector3d(1e6, 0.0, 0.0),
                new Vector3d(0.0, 1e6, 0.0));
            Vector3d center = new Vector3d(3e5, 3e5, 0.0);
            Vector3d dir = new Vector3d(1.0, 0.0, 5e-9).Normalized;
            Segment3d seg = new Segment3d(center, dir, 1e5);

            DistSegment3Triangle3 q = new DistSegment3Triangle3(seg, tri).Compute();

            Assert.True(q.Get() < 1e-6);
            Assert.True(q.SegmentClosest.Distance(center) < 1e-3);
            Assert.True(q.TriangleClosest.Distance(center) < 1e-3);
        }

        [Fact]
        public void SegmentTriangle_CollinearVerticesDistantSegment()
        {
            Triangle3d tri = new Triangle3d(
                new Vector3d(0.0, 0.0, 0.0),
                new Vector3d(0.1, 0.2, 0.3),
                new Vector3d(0.3, 0.6, 0.9));
            Segment3d seg = new Segment3d(
                new Vector3d(-1.0, 20.0, 30.0),
                new Vector3d(21.0, 20.0, 30.0));

            DistSegment3Triangle3 q = new DistSegment3Triangle3(seg, tri).Compute();
            double expected = Math.Sqrt(19.4 * 19.4 + 29.1 * 29.1);

            Assert.True(Math.Abs(q.Get() - expected) < 1e-9);
            Assert.True(Math.Abs(q.SegmentClosest.Distance(q.TriangleClosest) - q.Get()) < 1e-9);
        }

        [Fact]
        public void SegmentTriangle_CollapsedVerticesBarycentricCoords()
        {
            Triangle3d tri = new Triangle3d(
                new Vector3d(0.0, 0.0, 0.0),
                new Vector3d(0.0, 0.0, 0.0),
                new Vector3d(0.0, 0.0, 0.0));
            Segment3d seg = new Segment3d(
                new Vector3d(-1.0, 2.0, 0.0),
                new Vector3d(1.0, 2.0, 0.0));

            DistSegment3Triangle3 q = new DistSegment3Triangle3(seg, tri).Compute();

            Assert.True(Math.Abs(q.Get() - 2.0) < 1e-12);
            Assert.True(IsFiniteDouble(q.TriangleBaryCoords.x));
            Assert.True(IsFiniteDouble(q.TriangleBaryCoords.y));
            Assert.True(IsFiniteDouble(q.TriangleBaryCoords.z));
            double sum = q.TriangleBaryCoords.x + q.TriangleBaryCoords.y + q.TriangleBaryCoords.z;
            Assert.True(Math.Abs(sum - 1.0) < 1e-12);
        }

        [Fact]
        public void SegmentTriangle_LargeScaleInteriorIntersection()
        {
            double s = 1e78;
            Triangle3d tri = new Triangle3d(
                new Vector3d(0.0, 0.0, 0.0),
                new Vector3d(s, 0.0, 0.0),
                new Vector3d(0.0, s, 0.0));
            Vector3d center = new Vector3d(0.3 * s, 0.3 * s, 0.0);
            Segment3d seg = new Segment3d(center, new Vector3d(0.0, 0.0, 1.0), 1.0);

            DistSegment3Triangle3 q = new DistSegment3Triangle3(seg, tri).Compute();

            Assert.True(q.Get() <= 1e-10 * s);
            Assert.True(q.TriangleClosest.Distance(center) <= 1e-10 * s);
        }

        [Fact]
        public void SegmentTriangle_EndpointNearInteriorDistanceConsistency()
        {
            Triangle3d tri = new Triangle3d(
                new Vector3d(0.0, 0.0, 0.0),
                new Vector3d(1e6, 0.0, 0.0),
                new Vector3d(0.0, 1e6, 0.0));
            double gap = 1.0 / 1024.0;
            Segment3d seg = new Segment3d(
                new Vector3d(3e5, 3e5, gap),
                new Vector3d(3e5, 3e5, 128.0 + gap));

            DistSegment3Triangle3 q = new DistSegment3Triangle3(seg, tri).Compute();
            double direct = q.SegmentClosest.Distance(q.TriangleClosest);

            Assert.True(Math.Abs(q.Get() - gap) < 1e-6);
            Assert.True(Math.Abs(q.Get() - direct) < 1e-6);
        }
}
}
