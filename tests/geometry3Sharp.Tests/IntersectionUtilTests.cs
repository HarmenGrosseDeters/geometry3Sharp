using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> Line and ray against a sphere from near and far (issue 3916, wave 2 package 5, C41) </summary>
    public class IntersectionUtilTests
    {
        static Vector3d Unit(Random r)
        {
            Vector3d v;
            do { v = new Vector3d(2 * r.NextDouble() - 1, 2 * r.NextDouble() - 1, 2 * r.NextDouble() - 1); }
            while (v.LengthSquared > 1 || v.LengthSquared < 0.01);
            return v.Normalized;
        }

        [Fact]
        public void FiveCentimetreSphere_From5700Kilometres_HitsAndMisses()
        {
            var r = new Random(4);
            double radius = 0.05;
            for (int i = 0; i < 500; i++) {
                Vector3d c = 10 * Unit(r), d = Unit(r), side = d.Cross(Unit(r)).Normalized;
                double offset = (i % 2 == 0 ? 0.8 : 1.2) * radius;
                Vector3d o = c + offset * side - 5.7e6 * d;
                bool expected = i % 2 == 0;
                Assert.Equal(expected, IntersectionUtil.LineSphereTest(ref o, ref d, ref c, radius));
                Assert.Equal(expected, IntersectionUtil.RaySphereTest(ref o, ref d, ref c, radius));
                LinearIntersection line = IntersectionUtil.LineSphere(ref o, ref d, ref c, radius);
                Assert.Equal(expected, line.intersects);
                Assert.Equal(expected, IntersectionUtil.RaySphere(ref o, ref d, ref c, radius).intersects);
                if (expected)
                    Assert.InRange(line.parameter.b - line.parameter.a, 0.059, 0.061);      // 2 * 0.6 r
            }
        }

        /// <summary> near the sphere the old form was right: the same bits as before </summary>
        [Fact]
        public void NearLines_SameBitsAsBefore()
        {
            var r = new Random(5);
            int hits = 0;
            for (int i = 0; i < 20000; i++) {
                Vector3d o = 4 * r.NextDouble() * Unit(r), d = Unit(r), c = Vector3d.Zero;
                double a0 = o.LengthSquared - 1, a1 = d.Dot(o), discr = a1 * a1 - a0;
                if (Math.Abs(discr) < 1e-6)
                    continue;
                LinearIntersection res = IntersectionUtil.LineSphere(ref o, ref d, ref c, 1);
                Assert.Equal(discr > 0, res.intersects);
                if (discr > 0) {
                    hits++;
                    Assert.Equal(-a1 - Math.Sqrt(discr), res.parameter.a);
                    Assert.Equal(-a1 + Math.Sqrt(discr), res.parameter.b);
                }
            }
            Assert.True(hits > 1000);
        }

        [Fact]
        public void TangentLine_OneIntersection()
        {
            Vector3d o = new Vector3d(-5, 1, 0), d = Vector3d.AxisX, c = Vector3d.Zero;
            Assert.Equal(1, IntersectionUtil.LineSphere(ref o, ref d, ref c, 1).numIntersections);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void LineSphere_SameAnswerInEveryFrame(string name)
        {
            Similarity s = Similarity.ByName(name);
            var r = new Random(6);
            for (int i = 0; i < 2000; i++) {
                double far = i % 2 == 0 ? 3 : 1000;
                Vector3d o = far * Unit(r), d = (2 * r.NextDouble() * Unit(r) - o).Normalized, c = Vector3d.Zero;
                if (Math.Abs(o.Cross(d).Length - 1) < 0.01)
                    continue;       // (grazing)
                LinearIntersection a = IntersectionUtil.LineSphere(ref o, ref d, ref c, 1);
                Vector3d o1 = s.Apply(o), c1 = s.Apply(c), d1 = s.IsExact ? d : s.ApplyDirection(d).Normalized;
                LinearIntersection b = IntersectionUtil.LineSphere(ref o1, ref d1, ref c1, s.Scale);
                Assert.Equal(a.intersects, b.intersects);
                if (!a.intersects)
                    continue;
                if (s.IsExact) {
                    Assert.Equal(a.parameter.a, b.parameter.a / s.Scale);
                    Assert.Equal(a.parameter.b, b.parameter.b / s.Scale);
                } else
                    Assert.True(Math.Abs(a.parameter.a - b.parameter.a / s.Scale) < 1e-4 * far);
            }
        }
    }
}
