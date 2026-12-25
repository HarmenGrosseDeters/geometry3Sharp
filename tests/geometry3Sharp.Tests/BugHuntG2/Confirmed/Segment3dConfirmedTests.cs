using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG2.Confirmed
{
    public class Segment3dConfirmedTests
    {
        [Fact]
        public void DistanceSquared_NearLargeCoordinates_ShouldNotCancelToWrongMagnitude()
        {
            // Segment from (1e9 - 1e-3, -1, 0) to (1e9 + 1e-3, 1, 0):
            // Center = (1e9, 0, 0), Direction = (1e-3, 1, 0) / sqrt(1 + 1e-6).
            // Query point p = (1e9, 1e-5, 0) lies inside the segment's projection interval.
            // Exact perpendicular distance to line through Center along (1e-3, 1, 0):
            // d^2 = |(0, 1e-5, 0) x (1e-3, 1, 0)|^2 / (1 + 1e-6) = 1e-16 / (1 + 1e-6) ~= 9.99999e-17.
            var p0 = new Vector3d(1e9 - 1e-3, -1.0, 0.0);
            var p1 = new Vector3d(1e9 + 1e-3, 1.0, 0.0);
            var seg = new Segment3d(p0, p1);
            var p = new Vector3d(1e9, 1e-5, 0.0);

            double expected = 1e-16 / (1.0 + 1e-6);
            double actual = seg.DistanceSquared(p);

            double relErr = Math.Abs(actual - expected) / expected;
            Assert.True(relErr < 1e-6,
                string.Format("Expected DistanceSquared ~= {0:G17}, got {1:G17} (relErr = {2:G6})", expected, actual, relErr));
        }

        [Fact]
        public void DistanceSquaredWithParam_NearLargeCoordinates_ShouldNotCancelToWrongMagnitude()
        {
            var p0 = new Vector3d(1e9 - 1e-3, -1.0, 0.0);
            var p1 = new Vector3d(1e9 + 1e-3, 1.0, 0.0);
            var seg = new Segment3d(p0, p1);
            var p = new Vector3d(1e9, 1e-5, 0.0);

            double expected = 1e-16 / (1.0 + 1e-6);
            double actual = seg.DistanceSquared(p, out double t);

            double relErr = Math.Abs(actual - expected) / expected;
            Assert.True(relErr < 1e-6,
                string.Format("Expected DistanceSquared ~= {0:G17}, got {1:G17} (t = {2:G17}, relErr = {3:G6})", expected, actual, t, relErr));
        }

        [Fact]
        public void ImplicitFromSegment3f_DirectionAndTangentT_ShouldBeNormalizedInDouble()
        {
            // IParametricCurve3d.TangentT contract: "// returns normalized vector".
            // Converting a valid Segment3f to Segment3d leaves float-rounded Direction unnormalized in double.
            var segF = new Segment3f(Vector3f.Zero, new Vector3f(1.0f, 1.0f, 1.0f));
            Segment3d segD = segF;

            Vector3d tangent = segD.TangentT(0.5);
            Assert.True(tangent.IsNormalized,
                string.Format("Expected normalized tangent (|len^2 - 1| < {0}), got LengthSquared = {1:G17}",
                    MathUtil.ZeroTolerance, tangent.LengthSquared));
        }

        [Fact]
        public void ImplicitFromSegment3f_DistanceSquaredAndNearestPoint_ShouldBeZeroOnSegmentPoint()
        {
            // For a valid Segment3f of realistic length (~1.73e8), converting implicitly to Segment3d
            // and querying a point literally on the segment (PointAt(5e7)) must give distance ~0.
            var segF = new Segment3f(Vector3f.Zero, new Vector3f(1e8f, 1e8f, 1e8f));
            Segment3d segD = segF;
            Vector3d onSeg = segD.PointAt(5e7);

            double distSqr = segD.DistanceSquared(onSeg);
            Vector3d nearest = segD.NearestPoint(onSeg);
            double errDist = nearest.Distance(onSeg);

            Assert.True(distSqr < 1e-6 && errDist < 1e-3,
                string.Format("Point on segment had DistanceSquared = {0:G17}, NearestPoint error = {1:G17}", distSqr, errDist));
        }

        [Fact]
        public void Reverse_ShortSegmentAtLargeCoordinates_ShouldPreserveLengthAndNegateDirection()
        {
            // Reversing a segment centered at (1e9, 0, 0) with unit Direction (1, 0, 0) and Extent 5e-8 (Length = 1e-7)
            // must preserve Center and Length and negate Direction to (-1, 0, 0).
            var seg = new Segment3d(new Vector3d(1e9, 0.0, 0.0), Vector3d.AxisX, 5e-8);
            double origLength = seg.Length;

            seg.Reverse();

            Assert.True(Math.Abs(seg.Length - origLength) < 1e-12 && seg.Direction.Distance(-Vector3d.AxisX) < 1e-12,
                string.Format("Expected Length = {0:G17}, Direction = (-1,0,0); got Length = {1:G17}, Direction = {2}",
                    origLength, seg.Length, seg.Direction));
        }

        [Fact]
        public void Reverse_TwoEndpointShortTiltedSegmentAtLargeCoordinates_ShouldPreserveLengthAndNegateDirection()
        {
            // Two-endpoint constructor at 1e9 with dx = 1 ULP(1e9) = 2^-23 ~= 1.192e-7, dy = 1e-9.
            // Length is ~1.192e-7 (> 1e-9), Direction is nearly +AxisX.
            // Reversing must preserve Length and negate Direction.
            double ulp1e9 = Math.Pow(2.0, -23); // 1.1920928955078125e-7
            var p0 = new Vector3d(1e9, 0.0, 0.0);
            var p1 = new Vector3d(1e9 + ulp1e9, 1e-9, 0.0);
            var seg = new Segment3d(p0, p1);
            double origLength = seg.Length;
            Vector3d origDir = seg.Direction;

            seg.Reverse();

            Assert.True(Math.Abs(seg.Length - origLength) / origLength < 1e-6 && seg.Direction.Distance(-origDir) < 1e-6,
                string.Format("Expected Length = {0:G17}, Direction = {1}; got Length = {2:G17}, Direction = {3}",
                    origLength, -origDir, seg.Length, seg.Direction));
        }

        [Fact]
        public void Constructor_EndpointsWithNaN_ShouldNotReportZeroLength()
        {
            // A segment with a NaN endpoint does not have length 0; returning 0.0 silently hides NaN.
            var seg = new Segment3d(new Vector3d(double.NaN, 0.0, 0.0), new Vector3d(1.0, 0.0, 0.0));

            Assert.True(double.IsNaN(seg.Length) && double.IsNaN(seg.ArcLength),
                string.Format("Expected NaN Length/ArcLength for NaN endpoint, got Length = {0:G17}, ArcLength = {1:G17}",
                    seg.Length, seg.ArcLength));
        }

        [Fact]
        public void DistanceSquared_NaNExtent_ShouldNotReturnFiniteDistance()
        {
            // With Extent = NaN, both endpoint clamp comparisons are false and DistanceSquared
            // silently falls through to the interior projection, returning a finite 9.0.
            var seg = new Segment3d(Vector3d.Zero, Vector3d.AxisX, double.NaN);

            double d2 = seg.DistanceSquared(new Vector3d(10.0, 3.0, 0.0));

            Assert.True(double.IsNaN(d2),
                string.Format("Expected NaN DistanceSquared when Extent is NaN, got {0:G17}", d2));
        }

        [Fact]
        public void DistanceSquaredWithParam_NaNExtent_ShouldNotReturnFiniteDistanceAndParam()
        {
            var seg = new Segment3d(Vector3d.Zero, Vector3d.AxisX, double.NaN);

            double d2 = seg.DistanceSquared(new Vector3d(10.0, 3.0, 0.0), out double t);

            Assert.True(double.IsNaN(d2) && double.IsNaN(t),
                string.Format("Expected NaN DistanceSquared and t when Extent is NaN, got d2 = {0:G17}, t = {1:G17}", d2, t));
        }

        [Fact]
        public void NearestPoint_NaNExtent_ShouldNotReturnFinitePoint()
        {
            var seg = new Segment3d(Vector3d.Zero, Vector3d.AxisX, double.NaN);

            Vector3d pt = seg.NearestPoint(new Vector3d(10.0, 3.0, 0.0));

            Assert.True(double.IsNaN(pt.x) || double.IsNaN(pt.y) || double.IsNaN(pt.z),
                string.Format("Expected NaN NearestPoint when Extent is NaN, got {0}", pt));
        }
    }
}
