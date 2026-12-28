using System;
using System.Collections.Generic;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> QualityMesh2 puts no vertex beside a locked side within rounding: such a vertex left a triangle without area in a
    /// mesh reported as Success (issue #4061) </summary>
    public class QualityMesh2LockedSideTests
    {
        static readonly Vector2d[] Square = { new Vector2d(0, 0), new Vector2d(1, 0), new Vector2d(1, 1), new Vector2d(0, 1) };
        static readonly Vector2d[] Bar = { new Vector2d(0, 0), new Vector2d(5, 0), new Vector2d(5, 1), new Vector2d(0, 1) };
        static readonly Vector2d[] Ell = { new Vector2d(0, 0), new Vector2d(2, 0), new Vector2d(2, 1), new Vector2d(1, 1), new Vector2d(1, 2), new Vector2d(0, 2) };

        static ConstrainedMesh2Input Locked(Vector2d[] outline, double degrees, Func<Vector2d, Vector2d> map = null)
        {
            double a = degrees * Math.PI / 180, c = Math.Cos(a), s = Math.Sin(a);
            var input = new ConstrainedMesh2Input();
            foreach (var p in outline) {
                var q = new Vector2d(c * (p.x - 0.5) - s * (p.y - 0.5), s * (p.x - 0.5) + c * (p.y - 0.5));
                input.Points.Add(map == null ? q : map(q));
            }
            for (int i = 0; i < outline.Length; ++i) input.Segments.Add(new Mesh2Segment(i, (i + 1) % outline.Length, 0, locked: true));
            return input;
        }

        static ConstrainedMesh2 Run(QualityMesh2 mesher, ConstrainedMesh2Input input)
        {
            var result = mesher.Compute(input);
            Assert.Equal(Triangulation2Status.Success, result.Status);
            return result.Mesh;
        }

        // no triangle lower than 1e-8 of its longest side, or than the rounding of its coordinates if that is more
        static void AssertNoFlatTriangle(ConstrainedMesh2 mesh, string what)
        {
            foreach (var t in mesh.Triangles) {
                Vector2d a = mesh.Vertices[t.a], b = mesh.Vertices[t.b], c = mesh.Vertices[t.c];
                double longest = Math.Max((b - a).Length, Math.Max((c - b).Length, (a - c).Length));
                double coordinate = Math.Max(Math.Abs(a.x), Math.Abs(a.y));
                double height = Math.Abs((b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x)) / longest;
                Assert.True(height > Math.Max(1e-8 * longest, 16 * MathUtil.Epsilon * coordinate), what + ": triangle of height " + height);
            }
        }

        static void AssertWithinArea(ConstrainedMesh2 mesh, double area)
        {
            foreach (var t in mesh.Triangles) {
                Vector2d a = mesh.Vertices[t.a], b = mesh.Vertices[t.b], c = mesh.Vertices[t.c];
                Assert.True(0.5 * Math.Abs((b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x)) <= area * (1 + 1e-9));
            }
        }

        [Fact]
        public void TurnedSquare_AreaBoundOnly_HasNoFlatTriangle()
        {
            var mesher = new QualityMesh2 { MinAngle = 0, MaxArea = 1.0 / 25 };
            for (int degrees = 0; degrees < 90; ++degrees) {
                var mesh = Run(mesher, Locked(Square, degrees));
                AssertNoFlatTriangle(mesh, degrees + " degrees");
                AssertWithinArea(mesh, 1.0 / 25);
            }
        }

        // the other ways a point is chosen: with angle bounds (best candidate, fallbacks at the side), smoothing and coarsening
        [Theory]
        [InlineData(25, null, 0, 0)]
        [InlineData(25, 120.0, 0, 0)]
        [InlineData(25, null, 3, 0)]
        [InlineData(25, null, 0, 3)]
        [InlineData(0, null, 3, 0)]
        [InlineData(0, null, 0, 3)]
        public void OtherOptions_HaveNoFlatTriangle(double minAngle, double? maxAngle, int smoothing, int coarsening)
        {
            var mesher = new QualityMesh2 { MinAngle = minAngle, MaxAngle = maxAngle, SmoothingPasses = smoothing, CoarseningRounds = coarsening };
            foreach (var outline in new[] { Square, Bar, Ell })
                foreach (double degrees in new[] { 1.0, 2, 17, 33.3, 59, 82 })
                    foreach (double area in new[] { 1.0 / 25, 1.0 / 137, 1.0 / 318 }) {
                        mesher.MaxArea = area;
                        AssertNoFlatTriangle(Run(mesher, Locked(outline, degrees)), outline.Length + " corners, " + degrees + " degrees, area " + area);
                    }
        }

        [Fact]
        public void EverySimilarityOfThePlane_HasNoFlatTriangle_PowersOfTwoBitForBit()
        {
            var mesher = new QualityMesh2 { MinAngle = 0, MaxArea = 1.0 / 25 };
            var plain = Run(mesher, Locked(Ell, 1));
            foreach (var frame in Similarity.All2D()) {
                mesher.MaxArea = frame.ApplyLength(frame.ApplyLength(1.0 / 25));
                var mesh = Run(mesher, Locked(Ell, 1, frame.Apply2d));
                AssertNoFlatTriangle(mesh, frame.Name);
                if (!frame.IsExact) continue;
                Assert.Equal(plain.Triangles, mesh.Triangles);
                for (int i = 0; i < mesh.Vertices.Count; ++i) Assert.Equal(frame.Scale * plain.Vertices[i], mesh.Vertices[i]);
            }
        }

        [Fact]
        public void ASecondRunOnOneInstance_GivesTheSameMesh()
        {
            var mesher = new QualityMesh2 { MinAngle = 25, MaxArea = 1.0 / 137 };
            var first = Run(mesher, Locked(Bar, 2));
            var second = Run(mesher, Locked(Bar, 2));
            Assert.Equal(first.Triangles, second.Triangles);
            Assert.Equal(first.Vertices, second.Vertices);
        }

        [Theory]
        [InlineData(1.0)]
        [InlineData(4.149515568880993e+180)]   // 2^600
        [InlineData(2.409919865102884e-181)]   // 2^-600
        public void OnSide_IsWhatRoundingCannotTellFromTheSide(double scale)
        {
            double u = MathUtil.Epsilon / 2;
            bool OnSide(double x, double y) => QualityMesh2.Refiner.OnSide(Vector2d.Zero, new Vector2d(scale, 0), new Vector2d(x * scale, y * scale));
            Assert.True(OnSide(0.5, 0));
            Assert.True(OnSide(0.5, 32 * u));
            Assert.True(OnSide(0.5, -32 * u));
            Assert.False(OnSide(0.5, 1000 * u));
            Assert.False(OnSide(0.5, -1000 * u));
            Assert.False(OnSide(0, 0));
            Assert.False(OnSide(1, 0));
            Assert.False(OnSide(-1e-20, 0));
            Assert.False(OnSide(1.5, 0));
        }

        [Fact]
        public void OnSide_FarFromTheOrigin_AllowsTheRoundingOfTheCoordinates()
        {
            var a = new Vector2d(1e6, 1e6);
            var b = new Vector2d(1e6 + 1, 1e6);
            double step = Math.Pow(2, -33);   // one unit in the last place of 1e6
            Assert.True(QualityMesh2.Refiner.OnSide(a, b, new Vector2d(1e6 + 0.5, 1e6 + 16 * step)));
            Assert.False(QualityMesh2.Refiner.OnSide(a, b, new Vector2d(1e6 + 0.5, 1e6 + 200 * step)));
            // the y coordinate counts as well as x
            Assert.True(QualityMesh2.Refiner.OnSide(new Vector2d(0, 1e6), new Vector2d(0, 1e6 + 1), new Vector2d(16 * step, 1e6 + 0.5)));
        }
    }
}
