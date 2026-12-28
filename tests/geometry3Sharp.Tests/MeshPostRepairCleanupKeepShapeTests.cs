using System;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The cleanup of MeshAutoRepair (PostRepairCleanup = true) adds no crossing and keeps thin parts (#3423): without KeepShape it took a clean plate 0.0001 thick to one that crosses
    /// itself, and a needle collapse in a row moved a surface or took a fifth of a thin pin's volume.
    /// </summary>
    public class MeshPostRepairCleanupKeepShapeTests
    {
        static DMesh3 Slab(double x, double y, double z)
        {
            DMesh3 m = new GridBox3Generator { Box = new Box3d(Vector3d.Zero, 0.5 * new Vector3d(x, y, z)), EdgeVertices = 9 }.Generate().MakeDMesh();
            new MergeCoincidentEdges(m).Apply();
            return new DMesh3(new DMesh3(m, true), false, MeshComponents.None);
        }

        static DMesh3 Repaired(DMesh3 m)
        {
            var repair = new MeshAutoRepair(new DMesh3(m)) { PostRepairCleanup = false };
            Assert.True(repair.Apply());
            return repair.Mesh;
        }

        [Theory]
        [InlineData(12, 1e-4, 6)]
        [InlineData(12, 2e-3, 6)]
        [InlineData(1e-5, 1, 1e-5)]
        public void AThinPartKeepsItsShape(double x, double y, double z)
        {
            DMesh3 before = Repaired(Slab(x, y, z));
            var cleaned = new DMesh3(before);
            new MeshPostRepairCleanup(cleaned) { KeepShape = true }.Apply();
            Assert.False(MeshRepairMetrics.HasSelfIntersections(cleaned));
            Assert.True(cleaned.IsClosed());
            double volume = Invariance.Volume(before);
            Assert.InRange(Invariance.Volume(cleaned), volume * (1 - 1.001e-4), volume * (1 + 1.001e-4));
        }

        [Theory]
        [InlineData(12, 1e-4, 6)]
        [InlineData(12, 2e-3, 6)]
        public void TheCleanupStepKeepsAThinPlate(double x, double y, double z)
        {
            double volume = Invariance.Volume(Repaired(Slab(x, y, z)));
            var repair = new MeshAutoRepair(Slab(x, y, z)) { PostRepairCleanup = true };
            Assert.True(repair.Apply());
            Assert.False(repair.ResultSelfIntersects);
            Assert.InRange(Invariance.Volume(repair.Mesh), volume * (1 - 1.001e-4), volume * (1 + 1.001e-4));
        }

        [Fact]
        public void WithoutKeepShapeAThinPlateCrossesItself()
        {
            DMesh3 m = Repaired(Slab(12, 1e-4, 6));
            new MeshPostRepairCleanup(m) { KeepShape = false }.Apply();
            Assert.True(MeshRepairMetrics.HasSelfIntersections(m));
        }

        // a box with small, partly flat triangles (found by the review of PR 4462): a flip against a fold took 8 % of its volume
        [Fact]
        public void AFlipAgainstAFoldKeepsTheVolume()
        {
            double[] v = {
                0, 0, 0, 0.062922330701451895, 0.7348734483250714, 0.65267397013932427, -0.062449446484100356, 0.69886360070561848, 0.44779507366983151,
                -0.1253717771855522, -0.036009847619452799, -0.20487889646949281, -0.71013613262184072, 0.50734472072720371, -0.45775063299258928,
                -0.64721380192038869, 1.2422181690522751, 0.1949233371467351, -0.77258557910594094, 1.2062083214328221, -0.0099555593227576254,
                -0.83550790980739276, 0.4713348731077508, -0.66262952946208198, -0.74121836473051106, 0.85661203495328919, -0.23381221766714866,
                -0.74143915255708381, 0.85683714238175857, -0.23389740492648259, -0.74138348944522003, 0.85681337606337893, -0.23384917512812958,
                -0.74123178902692755, 0.85674860497317706, -0.23371773295144671 };
            int[] f = { 0,2,1, 0,3,2, 0,1,5, 0,5,4, 1,2,6, 1,6,5, 2,3,7, 2,7,6, 3,0,4, 3,4,7, 4,10,9, 4,5,10, 5,11,10, 5,6,11, 6,8,11, 6,7,8, 7,9,8, 7,4,9, 11,8,9, 11,9,10 };
            var m = new DMesh3();
            for (int i = 0; i < v.Length; i += 3)
                m.AppendVertex(new Vector3d(v[i], v[i + 1], v[i + 2]));
            for (int i = 0; i < f.Length; i += 3)
                m.AppendTriangle(f[i], f[i + 1], f[i + 2]);
            // as it is, and in 399 turned and slightly moved copies: without the distance limit for flips against a fold 18 of them lose volume
            var rng = new Random(1);
            for (int k = 0; k < 400; ++k) {
                var copy = new DMesh3(m);
                double jitter = k < 100 ? 0 : k < 200 ? 1e-12 : k < 300 ? 1e-6 : 1e-3;
                var axis = new Vector3d(rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, rng.NextDouble() - 0.5).Normalized;
                var turn = Quaterniond.AxisAngleD(axis, k == 0 ? 0 : 360 * rng.NextDouble());
                foreach (int vid in copy.VertexIndices())
                    copy.SetVertex(vid, turn * copy.GetVertex(vid) + jitter * new Vector3d(rng.NextDouble(), rng.NextDouble(), rng.NextDouble()));
                double volume = Invariance.Volume(Repaired(copy));
                var repair = new MeshAutoRepair(new DMesh3(copy)) { PostRepairCleanup = true };
                Assert.True(repair.Apply());
                Assert.True(repair.Mesh.IsClosed());
                double result = Invariance.Volume(repair.Mesh);
                Assert.True(Math.Abs(result - volume) <= 1.001e-4 * Math.Abs(volume), $"copy {k}: {result / volume}");
            }
        }

        // a cone with 2000 sides and a small flat tip: the tip's needles are collapsed one after the other onto vertices with thousands of triangles
        // (took 102 s when each collapse looked at all of them)
        [Fact]
        public void ManyTrianglesAtOneVertexStayFast()
        {
            const int n = 2000;
            var m = new DMesh3();
            int bottom = m.AppendVertex(Vector3d.Zero), top = m.AppendVertex(new Vector3d(0, 0, 1));
            for (int i = 0; i < n; ++i) {
                double a = 2 * Math.PI * i / n;
                m.AppendVertex(new Vector3d(Math.Cos(a), Math.Sin(a), 0));
                m.AppendVertex(new Vector3d(1e-4 * Math.Cos(a), 1e-4 * Math.Sin(a), 1));
            }
            for (int i = 0; i < n; ++i) {
                int a = 2 + 2 * i, b = 2 + 2 * ((i + 1) % n);
                m.AppendTriangle(bottom, b, a);
                m.AppendTriangle(a, b, b + 1);
                m.AppendTriangle(a, b + 1, a + 1);
                m.AppendTriangle(top, a + 1, b + 1);
            }
            var repair = new MeshAutoRepair(m) { PostRepairCleanup = true };
            var watch = System.Diagnostics.Stopwatch.StartNew();
            Assert.True(repair.Apply());
            Assert.True(repair.Mesh.IsClosed());
            Assert.True(watch.Elapsed.TotalSeconds < 5, $"{watch.Elapsed.TotalSeconds} s");
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void AThinPlateInAnyFrame(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            DMesh3 m = Repaired(Slab(12, 1e-4, 6));
            var here = new DMesh3(m);
            DMesh3 there = Invariance.Transformed(m, s);
            new MeshPostRepairCleanup(here) { KeepShape = true }.Apply();
            new MeshPostRepairCleanup(there) { KeepShape = true }.Apply();
            Assert.False(MeshRepairMetrics.HasSelfIntersections(there));
            if (s.IsExact)
                Assert.Equal("", Invariance.Difference(here, Invariance.MappedBack(there, s)));
        }
    }
}
