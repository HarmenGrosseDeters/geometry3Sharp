using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Cylinder and cone fits run RANSAC twice and keep the closer shape; if the other one fits nearly as well it stays
    /// a Success, with Ambiguous set and that shape in Alternative (#3555). The clouds come from the seeded
    /// generator of that search.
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

        // the first run of these ends on a wrong shape and the second one is closer: it is the result, and the
        // wrong one fits too badly to be offered. Iterations are those of the first run
        [Theory]
        [InlineData(303, 112, 95)]
        [InlineData(3559, 192, 133)]
        public void CloserSecondShape_IsTheResult(int seed, int inliers, int iterations)
        {
            Scene s = Make(seed);
            var fit = Fit(s, seed);
            Assert.True(fit.Compute());
            Assert.False(fit.Ambiguous);
            Assert.Null(fit.Alternative);
            Assert.Equal(inliers, fit.InlierCount);
            Assert.Equal(iterations, fit.Iterations);
            Assert.True(OnShape(s, fit) > 0.9 * s.Surface, OnShape(s, fit) + " of " + s.Surface);
        }

        // the second shape is closer, and the first one still fits nearly as well: it becomes the Alternative
        [Fact]
        public void SwappedShapes_KeepTheirSeeds_AndAreMarked()
        {
            Scene s = Make(1763);
            var fit = Fit(s, 1763);
            Assert.True(fit.Compute());
            Assert.True(fit.Ambiguous);
            Assert.True(OnShape(s, fit) > 0.9 * s.Surface);
            Assert.Equal(78, fit.InlierCount);
            Assert.Equal(1099, fit.Iterations);
            PrimitiveFit3 other = fit.Alternative;
            Assert.Equal(fit.Seed, other.Seed);
            Assert.Equal(PrimitiveFit3.Results.Success, other.Result);
            Assert.False(other.Ambiguous);
            Assert.Equal(28, other.InlierCount);
            Assert.Equal(other.InlierCount, other.IsInlier.Count(b => b));
            Assert.Equal(s.Points.Count, other.IsInlier.Length);
            Assert.True(other.RMSError > 0 && other.RMSError <= other.MaxError);
            Assert.Equal(fit.InlierDistance, other.InlierDistance);
        }

        [Fact]
        public void SecondRunWithoutAModel_IsMarkedWithoutAlternative()
        {
            Scene s = Make(6086);
            var fit = Fit(s, 6086);
            Assert.True(fit.Compute());
            Assert.True(fit.Ambiguous);
            Assert.Null(fit.Alternative);
            Assert.Equal(1179, fit.Iterations);
        }

        [Theory]
        [InlineData(1054)]
        [InlineData(1055)]
        [InlineData(27)]
        [InlineData(891)]
        [InlineData(1931)]
        [InlineData(2315)]
        public void SameShapeTwice_IsNotMarked(int seed)
        {
            Scene s = Make(seed);
            var fit = Fit(s, seed);
            Assert.True(fit.Compute());
            Assert.False(fit.Ambiguous);
            Assert.Null(fit.Alternative);
            Assert.True(OnShape(s, fit) > 0.9 * s.Surface);
        }

        [Theory]
        [InlineData(303)]
        [InlineData(3559)]
        public void GivenNormals_OfOneShape_AreNotMarked(int seed)
        {
            Scene s = Make(seed);
            var fit = Fit(s, seed, givenNormals: true);
            Assert.True(fit.Compute());
            Assert.False(fit.Ambiguous);
            Assert.Null(fit.Alternative);
        }

        // without RANSAC the least squares fit is the result; a RANSAC run that finds a closer shape only marks it
        [Theory]
        [InlineData(3)]
        [InlineData(7)]
        public void WithoutRansac_AWrongFitIsMarkedButKept(int seed)
        {
            Scene s = Make(seed);
            var fit = Fit(s, seed);
            fit.UseRansac = false;
            Assert.True(fit.Compute());
            Assert.True(fit.Ambiguous);
            Assert.True(OnShape(s, fit) <= 0.9 * s.Surface);
            Assert.True(OnShape(s, fit.Alternative) > 0.9 * s.Surface);
        }

        [Theory]
        [InlineData(2)]
        [InlineData(6)]
        public void WithoutRansac_ARightFitIsNotMarked(int seed)
        {
            Scene s = Make(seed);
            var fit = Fit(s, seed);
            fit.UseRansac = false;
            Assert.True(fit.Compute());
            Assert.False(fit.Ambiguous);
            Assert.Null(fit.Alternative);
        }

        // the second run ends on another shape, but one that fits much worse than the result: no second answer
        [Theory]
        [InlineData(4259)]
        [InlineData(5326)]
        public void MuchWorseSecondShape_IsNotMarked(int seed)
        {
            Scene s = Make(seed);
            var fit = Fit(s, seed);
            Assert.True(fit.Compute());
            Assert.True(OnShape(s, fit) > 0.9 * s.Surface);
            Assert.False(fit.Ambiguous);
            Assert.Null(fit.Alternative);
        }

        // a second shape with fewer inliers, so a somewhat worse fit, still counts (here both shapes are wrong)
        [Theory]
        [InlineData(5886)]
        [InlineData(6366)]
        public void SomewhatWorseSecondShape_IsStillMarked(int seed)
        {
            Scene s = Make(seed);
            var fit = Fit(s, seed);
            Assert.True(fit.Compute());
            Assert.True(fit.Ambiguous);
            Assert.True(fit.Alternative.InlierCount < fit.InlierCount);
        }

        // two cylinders in one cloud: both are real shapes, one is the result and the other the alternative
        [Fact]
        public void TwoShapesInOneCloud_AreBothReturned()
        {
            var pts = new List<Vector3d>();
            var r = new Random(5);
            foreach (double x in new[] { 0.0, 5.0 })
                for (int i = 0; i < 300; ++i) {
                    double a = 2 * Math.PI * r.NextDouble();
                    pts.Add(new Vector3d(x + Math.Cos(a), Math.Sin(a), 2 * r.NextDouble()));
                }
            var fit = new PrimitiveFit3(pts) { Primitive = PrimitiveFit3.Primitives.Cylinder, InlierDistance = 0.02 };
            Assert.True(fit.Compute());
            Assert.True(fit.Ambiguous);
            var centers = new[] { fit.Cylinder.Axis.Origin.x, fit.Alternative.Cylinder.Axis.Origin.x }.OrderBy(v => v).ToArray();
            Assert.InRange(centers[0], -0.02, 0.02);
            Assert.InRange(centers[1], 4.98, 5.02);
            var given = new PrimitiveFit3(pts, pts.Select((p, i) => new Vector3d(p.x - (i < 300 ? 0 : 5), p.y, 0).Normalized)) {
                Primitive = PrimitiveFit3.Primitives.Cylinder, InlierDistance = 0.02
            };
            Assert.True(given.Compute());
            Assert.True(given.Ambiguous);
        }

        [Fact]
        public void SameInstance_GivesTheSameAnswerAndResets()
        {
            Scene s = Make(1763);
            var fit = Fit(s, 1763);
            Assert.True(fit.Compute());
            bool[] first = fit.IsInlier, other = fit.Alternative.IsInlier;
            Assert.True(fit.Compute());
            Assert.True(fit.Ambiguous);
            Assert.Equal(first, fit.IsInlier);
            Assert.Equal(other, fit.Alternative.IsInlier);
            Scene clear = Make(1054);
            fit.Points = clear.Points.ToArray();
            fit.Primitive = clear.Primitive;
            fit.Seed = 1054;
            fit.InlierDistance = clear.InlierDistance;
            Assert.True(fit.Compute());
            Assert.False(fit.Ambiguous);
            Assert.Null(fit.Alternative);
        }

        public static IEnumerable<object[]> Frames()
        {
            foreach (Similarity frame in Similarity.All())
                foreach (int seed in new[] { 1055, 1763, 3559 })
                    yield return new object[] { frame.Name, seed };
        }

        // powers of two are exact, so the same bits; in a rotated or shifted frame the estimated normals differ
        // in their last bits and the runs can go another way, but a shape that is not marked is the right one
        [Theory]
        [MemberData(nameof(Frames))]
        public void EveryFrame_MarksOrReturnsTheRightShape(string frameName, int seed)
        {
            Similarity frame = Similarity.ByName(frameName);
            Scene s = Make(seed);
            var moved = Fit(s, seed, frame);
            Assert.True(moved.Compute());
            int on = s.Points.Take(s.Surface).Count(p => Math.Abs(moved.SignedDistance(frame.Apply(p))) < 2 * frame.ApplyLength(s.InlierDistance));
            Assert.True(moved.Ambiguous || on > 0.9 * s.Surface, on + " of " + s.Surface);
            if (frame.IsExact) {
                var basis = Fit(s, seed);
                Assert.True(basis.Compute());
                Assert.Equal(basis.Ambiguous, moved.Ambiguous);
                Assert.Equal(basis.IsInlier, moved.IsInlier);
                Assert.Equal(basis.Alternative?.IsInlier, moved.Alternative?.IsInlier);
                Assert.Equal(basis.RMSError * frame.Scale, moved.RMSError);
                Assert.Equal(basis.MaxError * frame.Scale, moved.MaxError);
                Assert.Equal(basis.Alternative?.RMSError * frame.Scale, moved.Alternative?.RMSError);
            }
        }
    }
}
