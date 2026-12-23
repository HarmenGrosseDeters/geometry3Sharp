using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Cylinder and cone fits with estimated normals: a shape that a second RANSAC run does not find again is
    /// reported as Ambiguous, not as Success (#3555). The clouds come from the seeded generator of that search;
    /// the Result is compared by name so that the file also compiles against a library without the value.
    /// </summary>
    public class PrimitiveFit3AmbiguityTests
    {
        sealed class Scene
        {
            public PrimitiveFit3.Primitives Primitive;
            public List<Vector3d> Points = new List<Vector3d>();
            public List<Vector3d> Normals = new List<Vector3d>();
            public int Surface;
            public double InlierDistance;
        }

        // an arc of a cylinder or a part of a cone with noise; on odd seeds also uniform outliers
        static Scene Make(int seed)
        {
            var r = new Random(seed);
            var s = new Scene { Primitive = (PrimitiveFit3.Primitives)(seed % 4) };
            Vector3d U() => new Vector3d(r.NextDouble() - .5, r.NextDouble() - .5, r.NextDouble() - .5).Normalized;
            double scale = seed % 9 == 8 ? Math.Pow(2, r.Next(-30, 31)) : 1;
            Vector3d c = U() * r.NextDouble() * 3;
            Vector3d z = U(), x = z.Cross(U()).Normalized, y = z.Cross(x);
            double R = 0.3 + 2 * r.NextDouble(), arc = Math.PI * (0.5 + 1.5 * r.NextDouble());
            double h = 0.5 + 3 * r.NextDouble(), half = (8 + 60 * r.NextDouble()) * Math.PI / 180;
            s.Surface = r.Next(60, 800);
            double noise = seed % 3 == 0 ? 0 : 0.001 * R;
            double outliers = seed % 2 == 0 ? 0 : 0.35 * r.NextDouble();
            for (int i = 0; i < s.Surface; ++i) {
                double a = arc * r.NextDouble(), v = r.NextDouble();
                Vector3d p, m;
                if (s.Primitive == PrimitiveFit3.Primitives.Cylinder) {
                    m = x * Math.Cos(a) + y * Math.Sin(a);
                    p = c + m * R + z * (h * v);
                } else {
                    double d = h * (0.15 + v);
                    Vector3d radial = x * Math.Cos(a) + y * Math.Sin(a);
                    p = c + z * d + radial * (d * Math.Tan(half));
                    m = radial * Math.Cos(half) - z * Math.Sin(half);
                }
                s.Points.Add((p + m * (noise * (2 * r.NextDouble() - 1))) * scale);
                s.Normals.Add(m);
            }
            var box = AxisAlignedBox3d.Empty;
            foreach (Vector3d p in s.Points) box.Contain(p);
            int count = (int)(outliers * s.Surface);
            for (int i = 0; i < count; ++i) {
                s.Points.Add(box.Min + new Vector3d(r.NextDouble() * box.Width, r.NextDouble() * box.Height, r.NextDouble() * box.Depth));
                s.Normals.Add(U());
            }
            s.InlierDistance = Math.Max(3 * noise * scale, 0.003 * R * scale);
            return s;
        }

        static PrimitiveFit3 Fit(Scene s, int seed, Similarity frame = null, bool givenNormals = false)
        {
            frame = frame ?? Similarity.Identity;
            return new PrimitiveFit3(s.Points.Select(frame.Apply), givenNormals ? s.Normals.Select(frame.ApplyDirection) : null) {
                Primitive = s.Primitive, Seed = seed, InlierDistance = frame.ApplyLength(s.InlierDistance)
            };
        }

        // surface points within twice the inlier distance of the fitted shape
        static int OnShape(Scene s, PrimitiveFit3 fit)
        {
            return s.Points.Take(s.Surface).Count(p => Math.Abs(fit.SignedDistance(p)) < 2 * s.InlierDistance);
        }

        // without the check each of these is a Success with less than 90 % of the surface points on the shape
        [Theory]
        [InlineData(1034)]
        [InlineData(1214)]
        [InlineData(1574)]
        [InlineData(3559)]
        [InlineData(4319)]
        public void WrongShape_IsAmbiguous_AndStaysReadable(int seed)
        {
            Scene s = Make(seed);
            var fit = Fit(s, seed);
            Assert.False(fit.Compute());
            Assert.Equal("Ambiguous", fit.Result.ToString());
            Assert.Equal(s.Points.Count, fit.IsInlier.Length);
            Assert.Equal(fit.InlierCount, fit.IsInlier.Count(b => b));
            Assert.True(fit.InlierCount > 0 && MathUtil.IsFinite(fit.RMSError));
        }

        // the second run finds the right shape here, the first does not: the better one is kept
        [Fact]
        public void Ambiguous_KeepsTheShapeOfLowerCost()
        {
            Scene s = Make(1934);
            var fit = Fit(s, 1934);
            Assert.False(fit.Compute());
            Assert.True(OnShape(s, fit) > 0.9 * s.Surface);
        }

        [Theory]
        [InlineData(1034)]
        [InlineData(1214)]
        public void GivenNormals_AreNotSecondGuessed(int seed)
        {
            Scene s = Make(seed);
            var fit = Fit(s, seed, givenNormals: true);
            Assert.True(fit.Compute());
            Assert.True(OnShape(s, fit) > 0.9 * s.Surface);
        }

        [Theory]
        [InlineData(1054)]
        [InlineData(1055)]
        public void RightShapeWithEstimatedNormals_IsSuccess(int seed)
        {
            Scene s = Make(seed);
            var fit = Fit(s, seed);
            Assert.True(fit.Compute());
            Assert.True(OnShape(s, fit) > 0.9 * s.Surface);
        }

        [Fact]
        public void SameInstance_GivesTheSameAnswerAndResets()
        {
            Scene s = Make(1574);
            var fit = Fit(s, 1574);
            Assert.False(fit.Compute());
            bool[] first = fit.IsInlier;
            int iterations = fit.Iterations;
            Assert.False(fit.Compute());
            Assert.Equal(first, fit.IsInlier);
            Assert.Equal(iterations, fit.Iterations);
            fit.Normals = s.Normals.ToArray();
            Assert.True(fit.Compute());
            Assert.Equal(PrimitiveFit3.Results.Success, fit.Result);
        }

        public static IEnumerable<object[]> Frames()
        {
            foreach (Similarity frame in Similarity.All())
                foreach (int seed in new[] { 1055, 1214, 3559 })
                    yield return new object[] { frame.Name, seed };
        }

        [Theory]
        [MemberData(nameof(Frames))]
        public void VerdictIsTheSameInEveryFrame(string frameName, int seed)
        {
            Similarity frame = Similarity.ByName(frameName);
            Scene s = Make(seed);
            var basis = Fit(s, seed);
            var moved = Fit(s, seed, frame);
            Assert.Equal(basis.Compute(), moved.Compute());
            Assert.Equal(basis.Result, moved.Result);
            if (frame.IsExact) {
                Assert.Equal(basis.IsInlier, moved.IsInlier);
                Assert.Equal(basis.RMSError * frame.Scale, moved.RMSError);
            }
        }
    }
}
