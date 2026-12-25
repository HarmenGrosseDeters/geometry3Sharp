using System;
using Xunit;
using g3;

namespace g3.Tests.BugHuntG5.Confirmed
{
    public class G6_R1_ConfirmedTests
    {
        private static bool IsFinite(double v)
        {
            return !double.IsNaN(v) && !double.IsInfinity(v);
        }

        [Fact]
        public void DistLine3Triangle3_GrazingLineIntersectingInterior()
        {
            Triangle3d tri = new Triangle3d(
                new Vector3d(0.0, 0.0, 0.0),
                new Vector3d(1e6, 0.0, 0.0),
                new Vector3d(0.0, 1e6, 0.0));
            Vector3d hit = new Vector3d(3e5, 3e5, 0.0);
            Vector3d dir = new Vector3d(1.0, 0.0, 5e-9).Normalized;
            DistLine3Triangle3 q = new DistLine3Triangle3(new Line3d(hit, dir), tri).Compute();

            Assert.True(q.Get() < 1e-6);
            Assert.True(q.LineClosest.Distance(hit) < 1e-3);
            Assert.True(q.TriangleClosest.Distance(hit) < 1e-3);
        }

        [Fact]
        public void DistSegment3Triangle3_GrazingSegmentIntersectingInterior()
        {
            Triangle3d tri = new Triangle3d(
                new Vector3d(0.0, 0.0, 0.0),
                new Vector3d(1e6, 0.0, 0.0),
                new Vector3d(0.0, 1e6, 0.0));
            Segment3d seg = new Segment3d(
                new Vector3d(1000.0, 1000.0, -1e-3),
                new Vector3d(4e5, 1000.0, 1e-3));
            DistSegment3Triangle3 q = new DistSegment3Triangle3(seg, tri).Compute();

            Assert.True(q.Get() < 1e-6);
            Assert.True(q.DistanceSquared < 1e-12);
        }

        [Fact]
        public void DistLine3Triangle3_CollapsedPointTriangleBaryCoords()
        {
            Vector3d p = new Vector3d(1.0, 2.0, 3.0);
            Triangle3d tri = new Triangle3d(p, p, p);
            Line3d line = new Line3d(new Vector3d(1.0, 5.0, 3.0), Vector3d.AxisZ);
            DistLine3Triangle3 q = new DistLine3Triangle3(line, tri).Compute();

            Assert.True(Math.Abs(q.Get() - 3.0) < 1e-12);
            Assert.True(IsFinite(q.TriangleBaryCoords.x) && IsFinite(q.TriangleBaryCoords.y) && IsFinite(q.TriangleBaryCoords.z));
            Assert.True(q.TriangleBaryCoords.x >= -1e-12 && q.TriangleBaryCoords.y >= -1e-12 && q.TriangleBaryCoords.z >= -1e-12);
            Assert.True(Math.Abs((q.TriangleBaryCoords.x + q.TriangleBaryCoords.y + q.TriangleBaryCoords.z) - 1.0) < 1e-12);
            Assert.True(tri.PointAt(q.TriangleBaryCoords).Distance(p) < 1e-12);
        }

        [Fact]
        public void DistSegment3Triangle3_CollapsedPointTriangleBaryCoords()
        {
            Vector3d p = new Vector3d(1.0, 2.0, 3.0);
            Triangle3d tri = new Triangle3d(p, p, p);
            Segment3d seg = new Segment3d(new Vector3d(1.0, 5.0, 0.0), new Vector3d(1.0, 5.0, 6.0));
            DistSegment3Triangle3 q = new DistSegment3Triangle3(seg, tri).Compute();

            Assert.True(Math.Abs(q.Get() - 3.0) < 1e-12);
            Assert.True(IsFinite(q.TriangleBaryCoords.x) && IsFinite(q.TriangleBaryCoords.y) && IsFinite(q.TriangleBaryCoords.z));
            Assert.True(q.TriangleBaryCoords.x >= -1e-12 && q.TriangleBaryCoords.y >= -1e-12 && q.TriangleBaryCoords.z >= -1e-12);
            Assert.True(Math.Abs((q.TriangleBaryCoords.x + q.TriangleBaryCoords.y + q.TriangleBaryCoords.z) - 1.0) < 1e-12);
            Assert.True(tri.PointAt(q.TriangleBaryCoords).Distance(p) < 1e-12);
        }

        [Fact]
        public void DistLine3Triangle3_SingleCollapsedEdgeVertexPermutation()
        {
            Vector3d a = new Vector3d(0.0, 0.0, 0.0);
            Vector3d b = new Vector3d(10.0, 0.0, 0.0);
            Line3d line = new Line3d(new Vector3d(0.0, 2.0, 0.0), Vector3d.AxisZ);
            Triangle3d[] perms = new Triangle3d[]
            {
                new Triangle3d(a, a, b),
                new Triangle3d(a, b, a),
                new Triangle3d(b, a, a)
            };

            for (int i = 0; i < perms.Length; i++)
            {
                Triangle3d tri = perms[i];
                DistLine3Triangle3 q = new DistLine3Triangle3(line, tri).Compute();
                Assert.True(Math.Abs(q.Get() - 2.0) < 1e-12);
                Assert.True(IsFinite(q.TriangleBaryCoords.x) && IsFinite(q.TriangleBaryCoords.y) && IsFinite(q.TriangleBaryCoords.z));
                Assert.True(tri.PointAt(q.TriangleBaryCoords).Distance(a) < 1e-12);
            }
        }

        [Fact]
        public void DistLine3Triangle3_CoplanarLineTouchingTinyTriangleVertex()
        {
            double h = 1e-16;
            Triangle3d tri = new Triangle3d(
                new Vector3d(0.0, 0.0, 0.0),
                new Vector3d(h, 0.0, 0.0),
                new Vector3d(0.0, h, 0.0));
            Line3d line = new Line3d(new Vector3d(h, 0.0, 0.0), Vector3d.AxisY);
            DistLine3Triangle3 q = new DistLine3Triangle3(line, tri).Compute();

            Assert.True(q.Get() < 1e-20);
            Assert.True(IsFinite(q.TriangleBaryCoords.x) && IsFinite(q.TriangleBaryCoords.y) && IsFinite(q.TriangleBaryCoords.z));
            Assert.True(q.TriangleClosest.Distance(new Vector3d(h, 0.0, 0.0)) < 1e-20);
        }

        [Fact]
        public void DistLine3Triangle3_LargeTriangleInteriorIntersection()
        {
            double L = 1e78;
            Triangle3d tri = new Triangle3d(
                new Vector3d(0.0, 0.0, 0.0),
                new Vector3d(L, 0.0, 0.0),
                new Vector3d(0.0, L, 0.0));
            Line3d line = new Line3d(new Vector3d(0.3 * L, 0.3 * L, 1.0), Vector3d.AxisZ);
            DistLine3Triangle3 q = new DistLine3Triangle3(line, tri).Compute();

            Assert.True(q.Get() < 1e-6 * L);
            Assert.True(q.DistanceSquared == 0.0);
        }

        [Fact]
        public void DistSegment3Triangle3_LargeTriangleSmallEndpointClearance()
        {
            double L = 1048576.0;
            double p = 262144.0;
            double gap = 0.002;
            Triangle3d tri = new Triangle3d(
                new Vector3d(0.0, 0.0, 0.0),
                new Vector3d(L, 0.0, 0.0),
                new Vector3d(0.0, L, 0.0));
            Segment3d seg = new Segment3d(
                new Vector3d(p, p, gap),
                new Vector3d(p, p, 1.0));
            DistSegment3Triangle3 q = new DistSegment3Triangle3(seg, tri).Compute();

            Assert.True(Math.Abs(q.Get() - gap) < 1e-9);
            Assert.True(Math.Abs(q.DistanceSquared - gap * gap) < 1e-12);
            Assert.True(Math.Abs(q.DistanceSquared - q.SegmentClosest.DistanceSquared(q.TriangleClosest)) < 1e-12);
        }

        [Fact]
        public void DistLine3Triangle3_CollapsedEdgeWithDistantLineOrigin()
        {
            Triangle3d tri = new Triangle3d(
                new Vector3d(0.0, 0.0, 0.0),
                new Vector3d(0.0, -10.0, 0.0),
                new Vector3d(0.0, 0.0, 0.0));
            double gap = 0.01;
            Line3d line = new Line3d(new Vector3d(1048576.0, gap, 0.0), Vector3d.AxisX);
            DistLine3Triangle3 q = new DistLine3Triangle3(line, tri).Compute();

            Assert.True(Math.Abs(q.Get() - gap) < 1e-9);
            Assert.True(Math.Abs(q.DistanceSquared - gap * gap) < 1e-11);
        }

        [Fact]
        public void DistSegment3Triangle3_ZeroExtentSegmentWithNonZeroDirection()
        {
            Triangle3d tri = new Triangle3d(
                new Vector3d(0.0, 0.0, 0.0),
                new Vector3d(1.0, 0.0, 0.0),
                new Vector3d(0.0, 0.0, 0.0));
            Vector3d center = new Vector3d(0.0, 2.0, 0.0);
            Segment3d segPoint = new Segment3d(center, center);
            Segment3d segZeroExtent = new Segment3d(center, Vector3d.AxisZ, 0.0);
            DistSegment3Triangle3 qPoint = new DistSegment3Triangle3(segPoint, tri).Compute();
            DistSegment3Triangle3 qZero = new DistSegment3Triangle3(segZeroExtent, tri).Compute();

            Assert.True(Math.Abs(qZero.Get() - 2.0) < 1e-12);
            Assert.True(Math.Abs(qZero.Get() - qPoint.Get()) < 1e-12);
            Assert.True(IsFinite(qZero.TriangleBaryCoords.x) && IsFinite(qZero.TriangleBaryCoords.y) && IsFinite(qZero.TriangleBaryCoords.z));
            Assert.True(tri.PointAt(qZero.TriangleBaryCoords).Distance(new Vector3d(0.0, 0.0, 0.0)) < 1e-12);
        }

        [Fact]
        public void DistSegment3Triangle3_LargeTrianglePiercingSegment()
        {
            double L = 1e78;
            Triangle3d tri = new Triangle3d(
                new Vector3d(0.0, 0.0, 0.0),
                new Vector3d(L, 0.0, 0.0),
                new Vector3d(0.0, L, 0.0));
            Segment3d seg = new Segment3d(
                new Vector3d(0.3 * L, 0.3 * L, -10.0),
                new Vector3d(0.3 * L, 0.3 * L, 10.0));
            DistSegment3Triangle3 q = new DistSegment3Triangle3(seg, tri).Compute();

            Assert.True(q.Get() < 1e-6 * L);
            Assert.True(q.DistanceSquared == 0.0);
        }

        [Fact]
        public void DistLine3Triangle3_SubnormalNormalLengthInteriorIntersection()
        {
            double L = 1e-85;
            Triangle3d tri = new Triangle3d(
                new Vector3d(0.0, 0.0, 0.0),
                new Vector3d(L, 0.0, 0.0),
                new Vector3d(0.0, L, 0.0));
            Vector3d hit = new Vector3d(0.3 * L, 0.3 * L, 0.0);
            Line3d line = new Line3d(hit, Vector3d.AxisZ);
            DistLine3Triangle3 q = new DistLine3Triangle3(line, tri).Compute();

            Assert.True(q.Get() < 1e-95);
            Assert.True(IsFinite(q.TriangleBaryCoords.x) && IsFinite(q.TriangleBaryCoords.y) && IsFinite(q.TriangleBaryCoords.z));
            Assert.True(q.TriangleClosest.Distance(hit) < 1e-95);
        }
}
}
