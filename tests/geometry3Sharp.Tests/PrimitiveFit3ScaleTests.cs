using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Cylinder and cone fits of clouds far larger or smaller than 1 (#3555): the least squares step must not
    /// depend on the size. The clouds come from the seeded generator of that search.
    /// </summary>
    public class PrimitiveFit3ScaleTests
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
            // only the cylinder and cone seeds are generated
            Assert.True(s.Primitive == PrimitiveFit3.Primitives.Cylinder || s.Primitive == PrimitiveFit3.Primitives.Cone);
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

        // each of these was a Success with less than 90 % of the surface points on the shape: the scenes are far
        // larger or smaller than 1, where the least squares step failed
        [Theory]
        [InlineData(1034)]
        [InlineData(1214)]
        [InlineData(1574)]
        [InlineData(1934)]
        [InlineData(3959)]
        [InlineData(4319)]
        public void LargeOrSmallCloud_WithEstimatedNormals_FindsTheShape(int seed)
        {
            Scene s = Make(seed);
            var fit = Fit(s, seed);
            Assert.True(fit.Compute());
            Assert.True(OnShape(s, fit) > 0.9 * s.Surface, OnShape(s, fit) + " of " + s.Surface);
        }

        // seeds 1054, 1055: clouds of size about 1; 1214 (cylinder), 3959 (cone): far from 1
        public static IEnumerable<object[]> Powers()
        {
            foreach (int exponent in new[] { -20, -10, -1, 1, 10, 20 })
                foreach (int seed in new[] { 1054, 1055, 1214, 3959 })
                    foreach (bool givenNormals in new[] { false, true })
                        yield return new object[] { exponent, seed, givenNormals };
        }

        [Theory]
        [MemberData(nameof(Powers))]
        public void PowersOfTwo_GiveTheSameFitBitForBit(int exponent, int seed, bool givenNormals)
        {
            var frame = new Similarity("scale 2^" + exponent, Math.Pow(2, exponent), Matrix3d.Identity, Vector3d.Zero);
            Scene s = Make(seed);
            var basis = Fit(s, seed, givenNormals: givenNormals);
            var moved = Fit(s, seed, frame, givenNormals);
            Assert.True(basis.Compute());
            Assert.True(moved.Compute());
            Assert.Equal(basis.IsInlier, moved.IsInlier);
            Assert.Equal(basis.RMSError * frame.Scale, moved.RMSError);
            Assert.Equal(basis.Iterations, moved.Iterations);
            Assert.Equal(basis.MaxError * frame.Scale, moved.MaxError);
            if (s.Primitive == PrimitiveFit3.Primitives.Cylinder) {
                Assert.Equal(basis.Cylinder.Axis.Direction, moved.Cylinder.Axis.Direction);
                Assert.Equal(basis.Cylinder.Axis.Origin * frame.Scale, moved.Cylinder.Axis.Origin);
                Assert.Equal(basis.Cylinder.Radius * frame.Scale, moved.Cylinder.Radius);
                Assert.Equal(basis.Cylinder.Height * frame.Scale, moved.Cylinder.Height);
            } else {
                Assert.Equal(basis.Cone.Axis, moved.Cone.Axis);
                Assert.Equal(basis.Cone.Apex * frame.Scale, moved.Cone.Apex);
                Assert.Equal(basis.Cone.Angle, moved.Cone.Angle);
                Assert.Equal(basis.Cone.Height * frame.Scale, moved.Cone.Height);
            }
        }

        // far from the origin a step of the axis or apex position was lost in the rounding of the coordinates
        public static IEnumerable<object[]> FarAway()
        {
            foreach (double distance in new[] { 1e8, 1e10, 1e11 })
                foreach (int seed in new[] { 1054, 1055, 1214, 3959 })
                    foreach (bool givenNormals in new[] { false, true })
                        yield return new object[] { distance, seed, givenNormals };
        }

        [Theory]
        [MemberData(nameof(FarAway))]
        public void FarFromTheOrigin_FitsAsCloselyAsNearIt(double distance, int seed, bool givenNormals)
        {
            Scene s = Make(seed);
            var near = Fit(s, seed, givenNormals: givenNormals);
            Assert.True(near.Compute());
            var shift = new Vector3d(distance, -0.7 * distance, 0.3 * distance) * s.InlierDistance * 100;
            s.Points = s.Points.Select(p => p + shift).ToList();
            var far = Fit(s, seed, givenNormals: givenNormals);
            Assert.True(far.Compute());
            Assert.True(OnShape(s, far) > 0.9 * s.Surface, OnShape(s, far) + " of " + s.Surface);
            // the coordinates themselves are rounded by about 1e-16 of their size
            double rounding = 1e-15 * shift.Length;
            Assert.True(far.RMSError < 1.05 * near.RMSError + rounding, far.RMSError + " against " + near.RMSError);
        }

        // one point far away must not spoil the least squares step: the size it works with is that of the inliers
        [Theory]
        [InlineData(1054)]
        [InlineData(1055)]
        public void FarOutlier_DoesNotSpoilTheFit(int seed)
        {
            Scene s = Make(seed);
            var without = Fit(s, seed, givenNormals: true);
            Assert.True(without.Compute());
            s.Points.Add(new Vector3d(1e8, 2e7, -3e7));
            s.Normals.Add(Vector3d.AxisY);
            var with = Fit(s, seed, givenNormals: true);
            Assert.True(with.Compute());
            Assert.True(with.RMSError < 1.02 * without.RMSError, with.RMSError + " against " + without.RMSError);
        }

        public static IEnumerable<object[]> Frames()
        {
            foreach (Similarity frame in Similarity.All())
                foreach (int seed in new[] { 1054, 1055, 1214 })
                    yield return new object[] { frame.Name, seed };
        }

        [Theory]
        [MemberData(nameof(Frames))]
        public void EveryFrame_FindsTheShape(string frameName, int seed)
        {
            Similarity frame = Similarity.ByName(frameName);
            Scene s = Make(seed);
            var fit = Fit(s, seed, frame);
            Assert.True(fit.Compute());
            int on = s.Points.Take(s.Surface).Count(p => Math.Abs(fit.SignedDistance(frame.Apply(p))) < 2 * frame.ApplyLength(s.InlierDistance));
            Assert.True(on > 0.9 * s.Surface, on + " of " + s.Surface);
        }

        [Theory]
        [InlineData(1214)]
        [InlineData(3959)]
        public void SameInstance_GivesTheSameFit(int seed)
        {
            Scene s = Make(seed);
            var fit = Fit(s, seed);
            Assert.True(fit.Compute());
            bool[] first = fit.IsInlier;
            double rms = fit.RMSError;
            Assert.True(fit.Compute());
            Assert.Equal(first, fit.IsInlier);
            Assert.Equal(rms, fit.RMSError);
        }
    }
}
