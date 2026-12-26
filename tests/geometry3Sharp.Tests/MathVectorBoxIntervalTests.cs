using System;
using System.Linq;
using Xunit;
using g3;

namespace geometry3Sharp.Tests
{
    // issue 3947: small angles of float vectors, UnitCross of small vectors, long index vectors, empty boxes and intervals,
    // and segments converted or reversed
    public class MathVectorBoxIntervalTests
    {
        [Theory]
        [InlineData(2e-4)]
        [InlineData(1e-6)]
        [InlineData(1.0)]
        [InlineData(Math.PI - 2e-4)]
        public void FloatVectors_Angle(double angle)
        {
            var a2 = new Vector2f(1, 0);
            var b2 = new Vector2f((float)Math.Cos(angle), (float)Math.Sin(angle));
            var a3 = new Vector3f(1, 0, 0);
            var b3 = new Vector3f(b2.x, b2.y, 0);
            var a4 = new Vector4f(1, 0, 0, 0);
            var b4 = new Vector4f(b2.x, 0, 0, b2.y);
            double expect = Math.Atan2(b2.y, b2.x), tol = 1e-6 * expect + 1e-12;
            foreach (float r in new[] { a2.AngleR(b2), b2.AngleR(a2), a3.AngleR(b3), a4.AngleR(b4) })
                Assert.InRange(r, expect - tol, expect + tol);
            // the lengths of the vectors do not matter (before, only unit vectors gave the angle)
            foreach (float k in new[] { 1f / (1L << 60), 3f, 1L << 50 })
                foreach (float r in new[] { (k * a2).AngleR(b2), a3.AngleR(k * b3), (a4 * k).AngleR(b4) })
                    Assert.InRange(r, expect - 2 * tol - 2e-7, expect + 2 * tol + 2e-7);
            foreach (float d in new[] { a2.AngleD(b2), a3.AngleD(b3), a4.AngleD(b4), MathUtil.PlaneAngleD(a3, new Vector3f(b2.x, 3, b2.y)) })
                Assert.InRange(d, (expect - tol) * MathUtil.Rad2Deg, (expect + tol) * MathUtil.Rad2Deg);
        }

        [Fact]
        public void FloatVectors_Angle_OfItselfAndOfZero()
        {
            var v = new Vector3f(1, 2, 3).Normalized;
            Assert.Equal(0f, v.AngleD(v));
            Assert.Equal(0f, new Vector2f(3, 4).Normalized.AngleR(new Vector2f(3, 4).Normalized));
            Assert.Equal(0f, new Vector4f(.5f, .5f, .5f, .5f).AngleD(new Vector4f(.5f, .5f, .5f, .5f)));
            // as before: a right angle to a zero vector
            Assert.Equal(90f, v.AngleD(Vector3f.Zero));
            Assert.Equal(90f, Vector2f.Zero.AngleD(new Vector2f(1, 0)));
            Assert.Equal(90f, new Vector4f(1, 0, 0, 0).AngleD(new Vector4f(0, 0, 0, 0)));
        }

        [Theory]
        [InlineData(1f)]
        [InlineData(3e-4f)]
        [InlineData(1e-12f)]
        [InlineData(1e-25f)]
        [InlineData(1e12f)]
        public void Vector3f_UnitCross_AtEverySize(float size)
        {
            Vector3f n = new Vector3f(size, 0, 0).UnitCross(new Vector3f(0, size, 0));
            Assert.Equal(0f, n.x);
            Assert.Equal(0f, n.y);
            Assert.InRange(n.z, 0.999999f, 1.000001f);
            var plane = new Plane3f(new Vector3f(0, 0, size), new Vector3f(size, 0, size), new Vector3f(0, size, size));
            Assert.InRange(plane.Normal.z, 0.999999f, 1.000001f);
            Assert.InRange(plane.Constant, 0.999999f * size, 1.000001f * size);
            Assert.Equal(Vector3f.Zero, new Vector3f(size, 0, 0).UnitCross(new Vector3f(3 * size, 0, 0)));
            Assert.Equal(Vector3f.Zero, new Vector3f(size, 0, 0).UnitCross(Vector3f.Zero));
        }

        [Fact]
        public void IndexVectors_Length_OfLargeComponents()
        {
            Assert.Equal(60000, new Index2i(36000, 48000).Length);
            Assert.Equal(75000, new Index3i(45000, 0, -60000).Length);
            Assert.Equal(100000, new Index4i(50000, 50000, 50000, 50000).Length);
            Assert.Equal(5, new Index2i(3, 4).Length);
        }

        [Fact]
        public void EmptyBoxes_StayEmpty()
        {
            var e3 = AxisAlignedBox3d.Empty;
            e3.Contract(1);
            Assert.Equal(AxisAlignedBox3d.Empty, e3);
            Assert.Equal(AxisAlignedBox3d.Empty, AxisAlignedBox3d.Empty.Contracted(1));
            e3.Scale(0, 0, 0);
            Assert.Equal(AxisAlignedBox3d.Empty, e3);
            e3.Scale(2, 3, 4);
            Assert.Equal(AxisAlignedBox3d.Empty, e3);
            e3.Contain(new Vector3d(5, 6, 7));
            Assert.Equal(new Vector3d(5, 6, 7), e3.Min);
            Assert.Equal(new Vector3d(5, 6, 7), e3.Max);

            var f3 = AxisAlignedBox3f.Empty;
            f3.Contract(1);
            f3.Scale(0, 0, 0);
            Assert.Equal(AxisAlignedBox3f.Empty, f3);

            var e2 = AxisAlignedBox2d.Empty;
            e2.Scale(0);
            e2.Scale(0, new Vector2d(3, 4));
            Assert.Equal(AxisAlignedBox2d.Empty, e2);
        }

        [Fact]
        public void Boxes_OpenAndClosedIntersection()
        {
            var a = new AxisAlignedBox3d(0, 0, 0, 1, 1, 1);
            var touching = new AxisAlignedBox3d(1, 0, 0, 2, 1, 1);
            var apart = new AxisAlignedBox3d(1.5, 0, 0, 2, 1, 1);
            var flat = new AxisAlignedBox3d(0, 0, 0, 1, 1, 0);
            Assert.False(a.Intersects(touching));
            Assert.False(flat.Intersects(flat));
            Assert.True(a.IntersectsOrTouches(touching));
            Assert.True(flat.IntersectsOrTouches(flat));
            Assert.False(a.IntersectsOrTouches(apart));
            Assert.False(a.IntersectsOrTouches(AxisAlignedBox3d.Empty));
            for (int axis = 0; axis < 3; ++axis)
                foreach (double at in new[] { -1.5, -1.0, 1.0, 1.5 }) {
                    Vector3d d = Vector3d.Zero;
                    d[axis] = at;
                    var other = new AxisAlignedBox3d(a.Min + d, a.Max + d);
                    Assert.Equal(Math.Abs(at) == 1, a.IntersectsOrTouches(other));
                    Assert.Equal(Math.Abs(at) == 1, ((AxisAlignedBox3f)a).IntersectsOrTouches((AxisAlignedBox3f)other));
                }
        }

        [Fact]
        public void EmptyInterval_HasNoLengthAndMeetsNothing()
        {
            foreach (var empty in new[] { Interval1i.Empty, IndexInterval(5, 3) }) {
                Assert.Equal(0, empty.Length);
                Assert.Equal(0, empty.LengthSquared);
                Assert.False(empty.Overlaps(Interval1i.Infinite));
                Assert.False(Interval1i.Infinite.Overlaps(empty));
                Assert.False(empty.Overlaps(new Interval1i(0, 10)));
                Assert.False(new Interval1i(0, 10).Overlaps(empty));
                Assert.Empty(empty);
            }
            Assert.Equal(7, new Interval1i(3, 10).Length);
            Assert.True(new Interval1i(3, 10).Overlaps(new Interval1i(10, 12)));
            // what loops over an interval stays as it was
            Assert.Empty(Interval1i.Range(0));
            Assert.Empty(IntSequence.Range(0));
            Assert.Single(IntSequence.Range(1));
            Assert.Empty(IntSequence.Range(0).ToArray());
            Assert.Equal(new[] { 2, 3, 4 }, IntSequence.Range(2, 3).ToArray());
        }
        static Interval1i IndexInterval(int a, int b) { return new Interval1i(a, b); }

        [Fact]
        public void FloatSegmentsAndLines_ConvertToUnitDirections()
        {
            var p0 = new Vector3f(0.1f, 0.2f, 0.3f);
            var p1 = new Vector3f(1000.7f, 500.3f, 250.9f);
            var sf = new Segment3f(p0, p1);
            Segment3d s = sf;
            Assert.InRange(s.Direction.Length, 1 - 1e-14, 1 + 1e-14);
            Assert.Equal((Vector3d)sf.Center, s.Center);
            Assert.InRange(s.DistanceSquared(s.P1), 0, 1e-20);
            Line3d l3 = new Line3f(p0, (p1 - p0).Normalized);
            Assert.InRange(l3.Direction.Length, 1 - 1e-14, 1 + 1e-14);
            Line2d l2 = new Line2f(new Vector2f(0, 0), new Vector2f(3, 7).Normalized);
            Assert.InRange(l2.Direction.Length, 1 - 1e-14, 1 + 1e-14);
        }

        [Fact]
        public void Reverse_KeepsAShortSegmentFarFromTheOrigin()
        {
            // the middle is rounded, so the ends computed from it differ from the given ones
            double ulp = Math.Pow(2.0, -23);
            var s3 = new Segment3d(new Vector3d(1e9, 0, 0), new Vector3d(1e9 + ulp, 1e-9, 0));
            Segment3d r3 = s3;
            r3.Reverse();
            Assert.Equal(-s3.Direction, r3.Direction);
            Assert.Equal(s3.Extent, r3.Extent);
            Assert.Equal(s3.Center, r3.Center);
            var s2 = new Segment2d(new Vector2d(1e9, 0), new Vector2d(1e9 + ulp, 1e-9));
            Segment2d r2 = s2;
            r2.Reverse();
            Assert.Equal(-s2.Direction, r2.Direction);
            Assert.Equal(s2.Extent, r2.Extent);
            Assert.Equal(s2.Center, r2.Center);
        }
    }
}
