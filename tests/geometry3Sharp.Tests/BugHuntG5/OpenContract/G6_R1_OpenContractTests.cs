using System;
using Xunit;
using g3;

namespace g3.Tests.BugHuntG5.OpenContract
{
    public class G6_R1_OpenContractTests
    {
        private static bool IsFinite(double v)
        {
            return !double.IsNaN(v) && !double.IsInfinity(v);
        }

        [Fact]
        public void DistLine3Triangle3_NaNLineAfterValidQuery()
        {
            Triangle3d tri = new Triangle3d(
                new Vector3d(0.0, 0.0, 0.0),
                new Vector3d(1.0, 0.0, 0.0),
                new Vector3d(0.0, 1.0, 0.0));
            DistLine3Triangle3 q = new DistLine3Triangle3(
                new Line3d(new Vector3d(0.25, 0.25, 5.0), Vector3d.AxisZ),
                tri);
            q.Compute();
            Assert.True(q.DistanceSquared == 0.0);

            q.Line = new Line3d(new Vector3d(double.NaN, 0.0, 0.0), Vector3d.AxisZ);
            double d2 = q.GetSquared();

            Assert.True(double.IsNaN(d2));
            Assert.True(double.IsNaN(q.Get()));
        }

        [Fact]
        public void DistSegment3Triangle3_NaNTriangleWithValidSegment()
        {
            Segment3d seg = new Segment3d(
                new Vector3d(0.0, 0.0, -1.0),
                new Vector3d(0.0, 0.0, 1.0));
            Triangle3d tri = new Triangle3d(
                new Vector3d(double.NaN, 0.0, 0.0),
                new Vector3d(1.0, 0.0, 0.0),
                new Vector3d(0.0, 1.0, 0.0));
            DistSegment3Triangle3 q = new DistSegment3Triangle3(seg, tri);
            double d2 = q.GetSquared();

            Assert.True(double.IsNaN(d2));
            Assert.True(double.IsNaN(q.Get()));
        }
}
}
