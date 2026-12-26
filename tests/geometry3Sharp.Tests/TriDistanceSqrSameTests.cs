using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> MeshQueries.TriDistanceSqr (tree searches) and DistPoint3Triangle3 are one algorithm: equal bit for bit (#3898) </summary>
    public class TriDistanceSqrSameTests
    {
        [Fact]
        public void TriDistanceSqr_EqualsDistanceSqr_BitForBit()
        {
            var r = new Random(12);
            Func<double> u = () => 2 * r.NextDouble() - 1;
            for (int i = 0; i < 20000; ++i) {
                double thin = Math.Pow(10, -12 * r.NextDouble()), size = Math.Pow(10, (i % 5 == 0) ? 180 * u() : 0);
                Vector3d a = size * new Vector3d(u(), u(), u()), b = size * new Vector3d(u(), u(), u());
                Vector3d c = a + r.NextDouble() * (b - a) + thin * size * new Vector3d(u(), u(), u());
                Vector3d p = size * new Vector3d(u(), u(), u());
                if (i % 7 == 0) c = b;
                var tri = new Triangle3d(a, b, c);
                double d = DistPoint3Triangle3.DistanceSqr(ref p, ref tri, out _, out _);
                Assert.Equal(d, MeshQueries.TriDistanceSqr(ref a, ref b, ref c, ref p));
            }
        }
    }
}
