using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> Ray against sphere and infinite cylinder, from near and far (issue 3916, wave 3 package 2) </summary>
    public class RayIntersectionTests
    {
        static Vector3d Unit(Random r)
        {
            Vector3d v;
            do { v = new Vector3d(2 * r.NextDouble() - 1, 2 * r.NextDouble() - 1, 2 * r.NextDouble() - 1); }
            while (v.LengthSquared > 1 || v.LengthSquared < 0.01);
            return v.Normalized;
        }

        [Fact]
        public void Cylinder_RaysFromOutside_AimedAtIt_AllHit()
        {
            var r = new Random(1);
            Vector3f c = new Vector3f(1, 2, 3), axis = (Vector3f)new Vector3d(0.3, 0.5, 0.8).Normalized;
            for (int i = 0; i < 1000; i++) {
                Vector3d perp = ((Vector3d)axis).Cross(Unit(r)).Normalized;
                Vector3d on = (Vector3d)c + (8 * r.NextDouble() - 4) * (Vector3d)axis;
                Vector3f origin = (Vector3f)(on + (3 + 50 * r.NextDouble()) * perp);
                Vector3f dir = (Vector3f)(on - (Vector3d)origin).Normalized;
                Assert.True(RayIntersection.InfiniteCylinder(origin, dir, c, axis, 2, out float t), $"ray {i}");
                double d = ((Vector3d)origin + t * (Vector3d)dir - (Vector3d)c).Cross((Vector3d)axis).Length;
                Assert.True(t > 0 && Math.Abs(d - 2) < 1e-4, $"ray {i}: t {t}, distance from the axis {d}");
            }
        }

        [Fact]
        public void Cylinder_OutsidePointingAway_OrPassing_Misses()
        {
            var o = new Vector3f(10, 0, 0);
            Assert.False(RayIntersection.InfiniteCylinder(o, Vector3f.AxisX, Vector3f.Zero, Vector3f.AxisZ, 2, out _));
            Assert.False(RayIntersection.InfiniteCylinder(o, Vector3f.AxisY, Vector3f.Zero, Vector3f.AxisZ, 2, out _));
            Assert.False(RayIntersection.InfiniteCylinder(o, Vector3f.AxisZ, Vector3f.Zero, Vector3f.AxisZ, 2, out _));
        }

        [Fact]
        public void Cylinder_FromInside_FarAlongTheAxis_ExitIsOnTheWall()
        {
            var r = new Random(8);
            Vector3f axis = (Vector3f)new Vector3d(0.3, 0.5, 0.8).Normalized;
            Vector3d ab = ((Vector3d)axis).Normalized;
            for (int i = 0; i < 500; i++) {
                Vector3f origin = (Vector3f)((10000 + 90000 * r.NextDouble()) * ab);
                Vector3f dir = (Vector3f)Unit(r);
                Vector3d ao = (Vector3d)origin;
                if (ao.Cross(ab).Length > 0.9 || ((Vector3d)dir).Cross(ab).Length < 0.5)
                    continue;       // (the rounded origin is not inside, or the ray runs along the wall)
                Assert.True(RayIntersection.InfiniteCylinder(origin, dir, Vector3f.Zero, axis, 1, out float t), $"ray {i}");
                double off = (ao + t * (Vector3d)dir).Cross(ab).Length - 1;
                Assert.True(Math.Abs(off) < 1e-4, $"ray {i}: {off} off the wall");
            }
        }

        [Theory]
        [InlineData(100f)]
        [InlineData(10000f)]
        [InlineData(1000000f)]
        public void Cylinder_FromFar_HitsAndMisses(float far)
        {
            var o = new Vector3f(-far, 0, 0);
            Assert.True(RayIntersection.InfiniteCylinder(o, Vector3f.AxisX, Vector3f.Zero, Vector3f.AxisZ, 1, out float t));
            Assert.InRange(t, far - 1 - 1e-7f * far, far - 1 + 1e-7f * far);
            o.y = 1.01f;
            Assert.False(RayIntersection.InfiniteCylinder(o, Vector3f.AxisX, Vector3f.Zero, Vector3f.AxisZ, 1, out _));
        }

        [Theory]
        [InlineData(100f)]
        [InlineData(10000f)]
        [InlineData(1000000f)]
        public void SphereFloat_FromFar_HitsAndMisses(float far)
        {
            var o = new Vector3f(-far, 0, 0);
            Assert.True(RayIntersection.Sphere(o, Vector3f.AxisX, Vector3f.Zero, 1, out float t));
            Assert.InRange(t, far - 1 - 1e-7f * far, far - 1 + 1e-7f * far);
            o.y = 0.99f;
            Assert.True(RayIntersection.Sphere(o, Vector3f.AxisX, Vector3f.Zero, 1, out _));
            o.y = 1.01f;
            Assert.False(RayIntersection.Sphere(o, Vector3f.AxisX, Vector3f.Zero, 1, out _));
        }

        [Fact]
        public void SphereDouble_FromFar_HitsAndMisses()
        {
            Vector3d o = new Vector3d(-1e9, 0, 0), dir = Vector3d.AxisX, c = Vector3d.Zero;
            Assert.True(RayIntersection.SphereSigned(ref o, ref dir, ref c, 1, out double t));
            Assert.InRange(t, 1e9 - 1 - 1e-6, 1e9 - 1 + 1e-6);
            o.y = 1.01;
            Assert.False(RayIntersection.SphereSigned(ref o, ref dir, ref c, 1, out _));
        }

        [Fact]
        public void FarAndPointingAway_Misses()
        {
            var o = new Vector3f(10000, 0, 0);
            Assert.False(RayIntersection.Sphere(o, Vector3f.AxisX, Vector3f.Zero, 1, out _));
            Assert.False(RayIntersection.InfiniteCylinder(o, Vector3f.AxisX, Vector3f.Zero, Vector3f.AxisZ, 1, out _));
        }

        /// <summary> near the sphere and the cylinder the float form was right: the same bits as before </summary>
        [Fact]
        public void NearRays_SameBitsAsTheFloatFormula()
        {
            var r = new Random(2);
            int hits = 0;
            for (int i = 0; i < 20000; i++) {
                Vector3f o = (Vector3f)(4 * r.NextDouble() * Unit(r)), d = (Vector3f)(Unit(r) - (Vector3d)o * 0.3).Normalized;
                Vector3f m = o;
                float b = m.Dot(d), c = m.Dot(m) - 1, discr = b * b - c;
                // (away from grazing, where the float form is only as good as its rounding)
                if (discr > 0.1f && !(c > 0 && b > 0)) {
                    hits++;
                    Vector3f zero = Vector3f.Zero;
                    Assert.True(RayIntersection.SphereSigned(ref o, ref d, ref zero, 1, out float t));
                    Assert.Equal(-b - (float)Math.Sqrt(discr), t);
                }
                Vector3f X = d.Cross(Vector3f.AxisZ), Y = o.Cross(Vector3f.AxisZ);
                float fa = X.Dot(X), fb = 2 * X.Dot(Y), fc = Y.Dot(Y) - 1;
                double fd = fb * fb - 4 * fa * fc;
                if (fd > 0.1 && fa > 0.1f && !(fc > 0 && fb > 0)) {
                    Assert.True(RayIntersection.InfiniteCylinderSigned(o, d, Vector3f.Zero, Vector3f.AxisZ, 1, out float t));
                    Assert.Equal((-fb - (float)Math.Sqrt(fd)) / (2 * fa), t);
                }
            }
            Assert.True(hits > 1000);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void SphereDouble_SameAnswerInEveryFrame(string name)
        {
            Similarity s = Similarity.ByName(name);
            var r = new Random(3);
            for (int i = 0; i < 2000; i++) {
                double far = i % 2 == 0 ? 3 : 1000;
                Vector3d o = far * Unit(r), aim = 2 * r.NextDouble() * Unit(r), d = (aim - o).Normalized, c = Vector3d.Zero;
                bool hit = RayIntersection.SphereSigned(ref o, ref d, ref c, 1, out double t);
                if (Math.Abs(o.Cross(d).Length - 1) < 0.01)
                    continue;       // (grazing)
                Vector3d o1 = s.Apply(o), c1 = s.Apply(c), d1 = s.ApplyDirection(d).Normalized;
                if (s.IsExact)
                    d1 = d;
                Assert.Equal(hit, RayIntersection.SphereSigned(ref o1, ref d1, ref c1, s.Scale, out double t1));
                if (!hit)
                    continue;
                if (s.IsExact)
                    Assert.Equal(t, t1 / s.Scale);
                else
                    Assert.True(Math.Abs(t - t1 / s.Scale) < 1e-4 * far, $"{name} {i}: {t} vs {t1 / s.Scale}");
            }
        }
    }
}
