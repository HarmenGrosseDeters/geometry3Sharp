using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The distance by which the booleans name the source of a triangle (ExactMeshBoolean.cand_point_triangle_dist and
    /// best_source) beside thin triangles, judged in exact arithmetic
    /// </summary>
    public class ProvenanceNeedleDistanceTests
    {
        [Fact]
        public void APointInsideANeedle_IsOnIt()
        {
            var a = new Vector3d(0.31, -0.62, 0.53);
            var d = new Vector3d(0.7, 0.45, -0.81);
            Vector3d aside = d.Cross(new Vector3d(0.1, 0.9, 0.2)).Normalized;
            Vector3d b = a + d, c = a + 0.37 * d + 1e-11 * aside;
            var needle = new DMesh3();
            needle.AppendTriangle(needle.AppendVertex(a), needle.AppendVertex(b), needle.AppendVertex(c));
            var corners = new[] { a + 0.2 * (b - a) + 0.3 * (c - a), a + 0.5 * (b - a) + 0.4 * (c - a), a + 0.1 * (b - a) + 0.8 * (c - a) };
            foreach (Vector3d p in corners)
                Assert.True(ExactMeshBoolean.cand_point_triangle_dist(p, a, b, c) < 1e-14);
            var candidate = new System.Collections.Generic.List<TriangleProvenance> { new TriangleProvenance { MeshIndex = 0, SourceTriangle = 0 } };
            Assert.True(ExactMeshBoolean.best_source(new[] { needle }, candidate, corners, 3e-15, out _, out double distance));
            Assert.True(distance <= 3e-15);
        }

        // needles and flat triangles of every width, the corners in every order, points beyond their ends, beside them and
        // inside them: never less than the true distance, never more than twice it beyond rounding, the same bits at 2^k
        [Fact]
        public void ThinTriangles_TheDistanceIsTheTrueOne()
        {
            var random = new Random(2);
            double Next() => random.NextDouble() * 2 - 1;
            Vector3d Direction() => new Vector3d(Next(), Next(), Next());
            double up = Math.Pow(2, 400), down = Math.Pow(2, -600);
            for (int i = 0; i < 6000; ++i) {
                Vector3d a = Direction(), d = i % 3 == 0 ? new Vector3d(1, 1, 1) * Next() : Direction();
                double width = i % 8 == 0 ? 0 : Math.Pow(10, -17 + 2 * (i % 8 - 1) + 2 * random.NextDouble());
                Vector3d aside = d.Cross(Direction()).Normalized;
                var t = new[] { a, a + d, a + d * (random.NextDouble() * 3 - 1) + aside * (width * d.Length) };
                t = new[] { t[i / 32 % 3], t[(i / 32 + 1) % 3], t[(i / 32 + 2) % 3] };
                double u = random.NextDouble(), v = random.NextDouble();
                if (u + v > 1) {
                    u = 1 - u;
                    v = 1 - v;
                }
                int where = i / 8 % 4;
                Vector3d p = where == 0 ? a + d * (random.NextDouble() * 4 - 2)
                    : where == 1 ? a + new Vector3d(d.x * u, d.y * v, d.z * random.NextDouble())
                    : where == 2 ? a + d * u + aside * (Next() * Math.Pow(10, -random.Next(2, 16)))
                    : t[0] + (t[1] - t[0]) * u + (t[2] - t[0]) * v;

                // (relative to a corner, as the booleans measure)
                Vector3d p0 = t[0], q = p - p0, b = t[1] - p0, c = t[2] - p0;
                var relative = new[] { Vector3d.Zero, b, c };
                double rounding = Math.Max(t[0].MaxAbs, Math.Max(t[1].MaxAbs, t[2].MaxAbs)) * Math.Pow(2, -48);
                double g = ExactMeshBoolean.cand_point_triangle_dist(q, Vector3d.Zero, b, c);
                Assert.True(ExactWithin.Triangle(q, relative, g + 2 * rounding), $"case {i}: {g} is too small");
                if (g > 100 * rounding)
                    Assert.False(ExactWithin.Triangle(q, relative, g / 2), $"case {i}: {g} is too large");
                Assert.Equal(g * up, ExactMeshBoolean.cand_point_triangle_dist(q * up, Vector3d.Zero, b * up, c * up));
                Assert.Equal(g * down, ExactMeshBoolean.cand_point_triangle_dist(q * down, Vector3d.Zero, b * down, c * down));
            }
        }

        // the same bits on every runtime (this runs on net10.0 and net48): inputs made with + - * / and sqrt only, thin
        // triangles of every width in both paths of the library's query, at moderate, tiny and huge scales
        [Fact]
        public void ThinTriangles_TheSameBitsOnEveryRuntime()
        {
            var random = new Random(5);
            double Next() => random.Next(-1000000, 1000001) / 1000000.0;
            Vector3d Direction() => new Vector3d(Next(), Next(), Next());
            ulong hash = 14695981039346656037;
            for (int i = 0; i < 3000; ++i) {
                Vector3d a = Direction(), d = Direction();
                double width = i % 16 == 0 ? 0 : 1.0 / (1L << (random.Next(5, 58)));
                Vector3d b = a + d, c = a + d * Next() + d.Cross(Direction()) * width, p = a + d * (2 * Next()) + Direction() * width;
                double scale = i % 5 == 0 ? 1.0 / (1L << 60) / (1L << 60) / (1L << 60) / (1L << 60) / (1L << 60) / (1L << 60) / (1L << 60) / (1L << 60)
                    : i % 7 == 0 ? (double)(1L << 62) * (1L << 62) * (1L << 62) * (1L << 62) : 1;
                double g = ExactMeshBoolean.cand_point_triangle_dist(p * scale, a * scale, b * scale, c * scale);
                hash = unchecked((hash ^ (ulong)BitConverter.DoubleToInt64Bits(g)) * 1099511628211);
            }
            Assert.Equal(9663834829848387520UL, hash);
        }
    }
}
