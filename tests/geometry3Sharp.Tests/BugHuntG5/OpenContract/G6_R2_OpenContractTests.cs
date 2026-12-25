using System;
using Xunit;
using g3;

namespace g3.Tests.BugHuntG5.OpenContract
{
    public class G6_R2_OpenContractTests
    {
        private static bool IsFiniteDouble(double v)
        {
            return !double.IsNaN(v) && !double.IsInfinity(v);
        }

        [Fact]
        public void LineTriangle_NaNInputPropagation()
        {
            Triangle3d validTri = new Triangle3d(
                new Vector3d(0.0, 0.0, 0.0),
                new Vector3d(1.0, 0.0, 0.0),
                new Vector3d(0.0, 1.0, 0.0));
            Line3d nanLine = new Line3d(
                new Vector3d(double.NaN, 0.0, 0.0),
                new Vector3d(1.0, 0.0, 0.0));
            DistLine3Triangle3 q1 = new DistLine3Triangle3(nanLine, validTri).Compute();

            Triangle3d partialNaNTri = new Triangle3d(
                new Vector3d(double.NaN, 0.0, 0.0),
                new Vector3d(1.0, 0.0, 0.0),
                new Vector3d(0.0, 1.0, 0.0));
            Line3d validLine = new Line3d(
                new Vector3d(0.0, 0.0, 1.0),
                new Vector3d(1.0, 0.0, 0.0));
            DistLine3Triangle3 q2 = new DistLine3Triangle3(validLine, partialNaNTri).Compute();

            Assert.True(double.IsNaN(q1.DistanceSquared));
            Assert.True(double.IsNaN(q2.DistanceSquared));
        }

        [Fact]
        public void SegmentTriangle_NaNInputPropagation()
        {
            Triangle3d validTri = new Triangle3d(
                new Vector3d(0.0, 0.0, 0.0),
                new Vector3d(1.0, 0.0, 0.0),
                new Vector3d(0.0, 1.0, 0.0));
            Segment3d nanSeg = new Segment3d(
                new Vector3d(10.0, double.NaN, 0.0),
                new Vector3d(1.0, 0.0, 0.0),
                1.0);
            DistSegment3Triangle3 q1 = new DistSegment3Triangle3(nanSeg, validTri).Compute();

            Triangle3d partialNaNTri = new Triangle3d(
                new Vector3d(double.NaN, 0.0, 0.0),
                new Vector3d(1.0, 0.0, 0.0),
                new Vector3d(0.0, 1.0, 0.0));
            Segment3d validSeg = new Segment3d(
                new Vector3d(10.0, 0.0, 0.0),
                new Vector3d(12.0, 0.0, 0.0));
            DistSegment3Triangle3 q2 = new DistSegment3Triangle3(validSeg, partialNaNTri).Compute();

            Assert.True(double.IsNaN(q1.DistanceSquared));
            Assert.True(double.IsNaN(q2.DistanceSquared));
        }
}
}
