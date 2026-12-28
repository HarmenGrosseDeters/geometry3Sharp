using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    // Rotations between nearly opposite directions, ray directions, normals of small triangles, 4D angles, 2x2 Orthonormalize (#3930, wave R11)
    public class DirectionMathTests
    {
        static Vector3d RandomDirection(Random random)
        {
            while (true) {
                var v = new Vector3d(random.NextDouble() - 0.5, random.NextDouble() - 0.5, random.NextDouble() - 0.5);
                if (v.Length > 0.1 && v.Length < 0.5)
                    return v.Normalized;
            }
        }

        // from all the way to exactly opposite: tilts of 1e-14 to 3 radians away from it
        [Fact]
        public void SetFromTo_AnyAngleIsAccurate()
        {
            var random = new Random(1);
            double worst = 0, worstFloat = 0, worstNear = 0, worstNearFloat = 0;
            for (int i = 0; i < 40000; ++i) {
                Vector3d from = RandomDirection(random), side = RandomDirection(random);
                double tilt = 3 * Math.Pow(10, -14 * random.NextDouble());
                Vector3d to = (Math.Sin(tilt) * from.Cross(side).Normalized - Math.Cos(tilt) * from).Normalized;
                var q = new Quaterniond(from * 3, to * 0.2);
                double error = (q * from).Distance(to);
                worst = Math.Max(worst, error);
                Assert.True(Math.Abs(q.Length - 1) < 1e-15);
                Vector3f from3 = ((Vector3f)from).Normalized, to3 = ((Vector3f)to).Normalized;
                var qf = new Quaternionf(from3, to3);
                double errorFloat = (new Quaterniond(qf.x, qf.y, qf.z, qf.w).Normalized * (Vector3d)from3).Distance(to3);
                worstFloat = Math.Max(worstFloat, errorFloat);
                if (tilt < 0.099) {
                    worstNear = Math.Max(worstNear, error);
                    worstNearFloat = Math.Max(worstNearFloat, errorFloat);
                }
            }
            Assert.True(worst < 1e-14, "double: " + worst);
            Assert.True(worstFloat < 5e-6, "float: " + worstFloat);
            Assert.True(worstNear < 3e-15, "double, up to 0.099 from opposite: " + worstNear);
            Assert.True(worstNearFloat < 6e-7, "float, up to 0.099 from opposite: " + worstNearFloat);
        }

        [Fact]
        public void Frame_ZNearlyDown()
        {
            for (double t = 1e-9; t < 1; t *= 1.3) {
                var down = new Vector3d(t, t / 8, -1);
                Assert.True(new Frame3d(Vector3d.Zero, down).Z.Distance(down.Normalized) < 1e-14, "double, tilt " + t);
                Assert.True(((Vector3d)new Frame3f(Vector3f.Zero, (Vector3f)down).Z).Distance(down.Normalized) < 2e-6, "float, tilt " + t);
            }
        }

        [Fact]
        public void SetFromTo_ExactlyOpposite()
        {
            foreach (Vector3d v in new[] { Vector3d.AxisX, Vector3d.AxisY, Vector3d.AxisZ, new Vector3d(1, 2, 3).Normalized, new Vector3d(-3, 0.1, 0.2).Normalized }) {
                Assert.True((new Quaterniond(v, -v) * v).Distance(-v) < 1e-15);
                Assert.True((new Quaternionf((Vector3f)v, -(Vector3f)v) * (Vector3f)v).Distance(-(Vector3f)v) < 1e-6f);
            }
        }

        [Fact]
        public void Ray3d_DirectionHasLengthOne()
        {
            for (double extra = 1e-3; extra > 1e-17; extra *= 0.3) {
                var ray = new Ray3d(Vector3d.Zero, new Vector3d(1 + extra, 0, 0));
                Assert.True(Math.Abs(ray.PointAt(1000).Length - 1000) < 1e-11, "length 1 + " + extra);
                Assert.Equal(1 + extra, new Ray3d(Vector3d.Zero, new Vector3d(1 + extra, 0, 0), true).Direction.x);
            }
            Assert.True(Math.Abs(new Ray3d(Vector3d.Zero, new Vector3d(1, 9e-5, 0)).PointAt(1000).Length - 1000) < 1e-11);
        }

        // (a second normalization would change the last bits of the results of every ray)
        [Fact]
        public void Ray3d_KeepsANormalizedDirection()
        {
            var random = new Random(2);
            for (int i = 0; i < 20000; ++i) {
                Vector3d d = RandomDirection(random);
                Assert.Equal(d, new Ray3d(Vector3d.Zero, d).Direction);
            }
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void UnitCross_Invariant(string name)
        {
            Similarity s = Similarity.ByName(name);
            Vector3d a = new Vector3d(0.3, -0.2, 0.7), b = new Vector3d(0.1, 0.8, -0.4), normal = a.UnitCross(b);
            Vector3d scaled = (s.Scale * (s.Rotation * a)).UnitCross(s.Scale * (s.Rotation * b));
            if (s.IsExact)
                Assert.Equal(normal, scaled);
            else
                Assert.True(scaled.Distance(s.ApplyDirection(normal)) < 1e-14);
        }

        [Fact]
        public void PlaneOfASmallTriangle()
        {
            Vector3d p0 = new Vector3d(1, 2, 0), up = new Vector3d(1, 2, 1);
            Assert.True(Math.Abs(new Plane3d(p0, p0 + new Vector3d(1e-6, 0, 0), p0 + new Vector3d(1e-6, 1e-10, 0)).DistanceTo(up) - 1) < 1e-15);
            for (double size = 1; size > 1e-70; size *= 0.01) {
                Vector3d x = new Vector3d(size, 0, 0), y = new Vector3d(0.5 * size, size, 0);
                Assert.True(x.UnitCross(y).Distance(new Vector3d(0, 0, 1)) < 1e-15);
                Assert.True(y.UnitCross(x).Distance(new Vector3d(0, 0, -1)) < 1e-15);
                Assert.True(new Plane3d(Vector3d.Zero, x, y).Normal.Distance(new Vector3d(0, 0, 1)) < 1e-15);
            }
        }

        // a needle of 1e-6 with a tip angle of 1e-12, and vectors so long that the limit stays absolute
        [Fact]
        public void UnitCross_TinyAngles()
        {
            Assert.True(new Vector3d(1e-6, 0, 0).UnitCross(new Vector3d(1e-6, 1e-18, 0)).Distance(new Vector3d(0, 0, 1)) < 1e-15);
            Assert.True(new Vector3d(1e10, 0, 0).UnitCross(new Vector3d(1e10, 1e-7, 0)).Distance(new Vector3d(0, 0, 1)) < 1e-15);
            Assert.True(new Vector3d(100, 0, 0).UnitCross(new Vector3d(100, 5e-18, 0)).Distance(new Vector3d(0, 0, 1)) < 1e-15);
            Assert.Equal(Vector3d.Zero, new Vector3d(1, 0, 0).UnitCross(new Vector3d(1, 1e-16, 0)));
        }

        // points on one line have no plane: what is left of the cross product is the rounding of the coordinates
        [Fact]
        public void PlaneOfPointsOnOneLineHasNoNormal()
        {
            Vector3d p = new Vector3d(1.1, 2.2, 3.3), d = new Vector3d(0.001, 0.002, 0.003);
            Assert.Equal(Vector3d.Zero, new Plane3d(p, p + d, p + 2 * d).Normal);
            var random = new Random(7);
            for (int i = 0; i < 50000; ++i) {
                double size = Math.Pow(10, 7 * random.NextDouble()), step = Math.Pow(10, -6 * random.NextDouble());
                p = size * RandomDirection(random);
                d = step * RandomDirection(random);
                double t = Math.Pow(10, 4 * random.NextDouble() - 2) * (i % 2 == 0 ? 1 : -1);
                Assert.Equal(Vector3d.Zero, new Plane3d(p, p + d, p + t * d).Normal);
                // (the same points with the third one well beside the line)
                Vector3d side = d.UnitCross(RandomDirection(random)) * (1e-14 * size + 1e-10 * step);
                Assert.True(Math.Abs(new Plane3d(p, p + d, p + 0.5 * d + side).Normal.Length - 1) < 1e-15);
            }
        }

        [Fact]
        public void PlaneLimit_FitsTheCoordinates()
        {
            // points on a line through the origin, each rounded: the cross product is 1.04 times 4.4e-16 times the largest coordinate times the edges
            Assert.Equal(Vector3d.Zero, new Plane3d(new Vector3d(1.1355387546998674, -1.240991906717974, 1.1385332642350345),
                new Vector3d(-1.1285289933935048, 1.2331183383679414, -1.1313957590013466), new Vector3d(-1.0882962524306936, 1.1891531183837758, -1.0910588625137108)).Normal);
            // a low triangle on a wall far out: y and z are near 0 and exact enough
            Vector3d p = new Vector3d(1e7, 0, 0), q = new Vector3d(1e7, 1, 0), r = new Vector3d(1e7, 0.5, 1e-9);
            Vector3d turned(Vector3d v, int k) => k == 0 ? v : (k == 1 ? new Vector3d(v.z, v.x, v.y) : new Vector3d(v.y, v.z, v.x));
            for (int k = 0; k < 3; ++k) {
                Assert.True(turned(new Vector3d(1, 0, 0), k).Distance(new Plane3d(turned(p, k), turned(q, k), turned(r, k)).Normal) < 1e-15);
                Assert.True(turned(new Vector3d(-1, 0, 0), k).Distance(new Plane3d(turned(q, k), turned(p, k), turned(r, k)).Normal) < 1e-15);
            }
            // points on a line through the origin, the one near it in each of the three places
            var random = new Random(8);
            for (int i = 0; i < 5000; ++i) {
                Vector3d far = 1e6 * RandomDirection(random);
                double t = 0.1 + 2 * random.NextDouble();
                Assert.Equal(Vector3d.Zero, new Plane3d(1e-6 * far, far, t * far).Normal);
                Assert.Equal(Vector3d.Zero, new Plane3d(far, 1e-6 * far, t * far).Normal);
                Assert.Equal(Vector3d.Zero, new Plane3d(far, t * far, 1e-6 * far).Normal);
            }
        }

        [Fact]
        public void UnitCross_ParallelIsZero()
        {
            var random = new Random(3);
            for (int i = 0; i < 20000; ++i) {
                Vector3d d = RandomDirection(random) * Math.Pow(10, -12 * random.NextDouble());
                Assert.Equal(Vector3d.Zero, d.UnitCross(d));
                Assert.Equal(Vector3d.Zero, d.UnitCross(-0.3 * d));
                Assert.Equal(Vector3d.Zero, d.UnitCross(Vector3d.Zero));
            }
        }

        [Fact]
        public void Vector4d_AnglesNearZeroAndHalfTurn()
        {
            var random = new Random(4);
            for (int i = 0; i < 5000; ++i) {
                Vector4d u = new Vector4d(random.NextDouble() - 0.5, random.NextDouble() - 0.5, random.NextDouble() - 0.5, random.NextDouble() + 0.1).Normalized;
                Vector4d w = new Vector4d(-u.y, u.x, -u.w, u.z);         // (perpendicular to u, length 1)
                double angle = Math.PI * Math.Pow(10, -12 * random.NextDouble());
                Vector4d v = Math.Cos(angle) * u + Math.Sin(angle) * w;
                Assert.Equal(0, u.AngleR(u));
                Assert.Equal(Math.PI, u.AngleR(-u));
                Assert.True(Math.Abs(u.AngleR(v) - angle) < 2e-15, "angle " + angle);
                Assert.True(Math.Abs(u.AngleR(-v) - (Math.PI - angle)) < 2e-15, "half turn less " + angle);
                Assert.True(Math.Abs((5 * u).AngleR(0.01 * v) - angle) < 2e-15);
                Assert.True(Math.Abs(Vector4d.AngleD(u, v) - angle * MathUtil.Rad2Deg) < 1e-13);
            }
            Assert.Equal(Math.PI / 2, new Vector4d(1, 0, 0, 0).AngleR(Vector4d.Zero));
            Assert.Equal(Math.PI / 2, Vector4d.Zero.AngleR(new Vector4d(1, 0, 0, 0)));
            foreach (double size in new[] { 1e-300, 1e-161, 1e154, 1e200, 1e300 }) {
                Vector4d a = new Vector4d(size, size, 0, 0), x = new Vector4d(1, 0, 0, 0);
                Assert.Equal(Math.PI, a.AngleR(-a));
                Assert.Equal(0, new Vector4d(0, 0, -size, 0).AngleR(new Vector4d(0, 0, -3, 0)));
                Assert.Equal(Math.PI / 4, a.AngleR(x), 14);
                Assert.Equal(Math.PI / 4, x.AngleR(a), 14);
            }
        }

        // columns that differ by one bit: still on the right side of each other
        [Fact]
        public void Matrix2_OrthonormalizeKeepsTheSide()
        {
            var random = new Random(6);
            for (int i = 0; i < 2000; ++i) {
                float x = 1 + (float)random.NextDouble(), y = 1 + (float)random.NextDouble(), next = x + 1.2e-7f;
                Assert.True(next > x);
                var right = new Matrix2f(x, next, y, y);
                right.Orthonormalize();
                Assert.True(right.m00 * right.m11 - right.m10 * right.m01 < -0.99f);
                var left = new Matrix2f(next, x, y, y);
                left.Orthonormalize();
                Assert.True(left.m00 * left.m11 - left.m10 * left.m01 > 0.99f);
            }
        }

        [Fact]
        public void Matrix2_OrthonormalizeIsOrthogonal()
        {
            var random = new Random(5);
            for (int i = 0; i < 20000; ++i) {
                // the second column is turned from the first one by a small to a large angle, to either side
                double direction = 7 * random.NextDouble(), turn = 3 * Math.Pow(10, -5 * random.NextDouble()) * (i % 2 == 0 ? 1 : -1);
                double l0 = 0.1 + 5 * random.NextDouble(), l1 = 0.1 + 5 * random.NextDouble();
                double x0 = Math.Cos(direction), y0 = Math.Sin(direction);
                var m = new Matrix2d(l0 * x0, l1 * Math.Cos(direction + turn), l0 * y0, l1 * Math.Sin(direction + turn));
                m.Orthonormalize();
                double side = turn > 0 ? 1 : -1;
                Assert.True(new Vector2d(m.m00, m.m10).Distance(new Vector2d(x0, y0)) < 1e-15);
                Assert.True(new Vector2d(m.m01, m.m11).Distance(new Vector2d(-side * y0, side * x0)) < 1e-15);

                var f = new Matrix2f((float)(l0 * x0), (float)(l1 * Math.Cos(direction + turn)), (float)(l0 * y0), (float)(l1 * Math.Sin(direction + turn)));
                f.Orthonormalize();
                Assert.True(new Vector2d(f.m00, f.m10).Distance(new Vector2d(x0, y0)) < 3e-7);
                Assert.True(new Vector2d(f.m01, f.m11).Distance(new Vector2d(-side * y0, side * x0)) < 3e-7);
            }
        }
    }
}
