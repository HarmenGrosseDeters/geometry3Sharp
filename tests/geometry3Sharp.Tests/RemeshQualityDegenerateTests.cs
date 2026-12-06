using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2210: RemeshQualityPass must not make a triangle below the degenerate area of MeshRobustRepair.NotCleanReason
    /// (1e-12 of the diagonal squared). The inputs are clean solids with slivers just above that area, from the pipeline
    /// fuzzer's nightly chains (the outputs of MeshMiteredOffset and of near-degenerate Booleans); a split halved such a
    /// sliver without lowering its smallest angle.
    /// </summary>
    public class RemeshQualityDegenerateTests
    {
        [Fact]
        public void OrdinaryInput_SameAsWithoutTheGuard()
        {
            // a sphere without slivers: no operation makes a triangle near the degenerate area, so the guard never decides
            // (the same mesh with the guard switched off)
            DMesh3 sphere = Defects.Sphere(Vector3d.Zero, 1, 6);
            var rnd = new Random(3);
            foreach (int v in sphere.VertexIndices().ToList())
                sphere.SetVertex(v, sphere.GetVertex(v) * (1 + 0.05 * (rnd.NextDouble() - 0.5)));
            DMesh3 a = new DMesh3(sphere), b = new DMesh3(sphere);
            new RemeshQualityPass(a, sphere) { MaxDeviation = 0.01 }.Compute();
            new RemeshQualityPass(b, sphere) { MaxDeviation = 0.01, DegenerateGuard = false }.Compute();
            Assert.Equal("", Invariance.Difference(a, b));
        }

        // a micro patch: a 7 x 7 grid of cells of 1e-6 with jittered inner corners (poor angles), and one big triangle that makes the
        // diagonal about 1. Its triangles are well below the degenerate area (1e-12 of the diagonal squared) already, so every
        // operation on them makes a triangle below it: refused by the guard, accepted by the angle rule and the band
        static DMesh3 MicroPatch(int seed, double scale)
        {
            var rnd = new Random(seed);
            var m = new DMesh3();
            const int n = 7;
            for (int j = 0; j <= n; ++j)
                for (int i = 0; i <= n; ++i) {
                    bool edge = i == 0 || j == 0 || i == n || j == n;
                    double dx = edge ? 0 : (rnd.NextDouble() - 0.5) * 0.9, dy = edge ? 0 : (rnd.NextDouble() - 0.5) * 0.9;
                    m.AppendVertex(new Vector3d((i + dx) * 1e-6 * scale, (j + dy) * 1e-6 * scale, 0));
                }
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i) {
                    int a = j * (n + 1) + i, b = a + 1, c = a + n + 2, d = a + n + 1;
                    if (((i + j + seed) & 1) == 0) { m.AppendTriangle(a, b, c); m.AppendTriangle(a, c, d); }
                    else { m.AppendTriangle(a, b, d); m.AppendTriangle(b, c, d); }
                }
            int p = m.AppendVertex(new Vector3d(0.5 * scale, 0, 0)), q = m.AppendVertex(new Vector3d(1.0 * scale, 0, 0)), r = m.AppendVertex(new Vector3d(0.75 * scale, 0.43 * scale, 0));
            m.AppendTriangle(p, q, r);
            return m;
        }

        [Theory]
        [InlineData("flip")]
        [InlineData("collapse")]
        [InlineData("split")]
        [InlineData("relocation")]
        public void EachOperation_AloneRefusesTheTrianglesBelowTheDegenerateArea(string operation)
        {
            // one operation at a time, on a patch where it works without the guard (the guard switched off: 8 to 28 operations) and
            // does nothing with it, so that the guard of every call site (flip, collapse, split, relocation) is decided by this test
            foreach (Similarity s in Similarity.All().Where(x => x.IsExact)) {
                DMesh3 input = Invariance.Transformed(MicroPatch(3, 1), s);
                int Run(bool guard, out DMesh3 result, out int rejected)
                {
                    result = new DMesh3(input);
                    var pass = new RemeshQualityPass(result, input) {
                        MaxDeviation = s.ApplyLength(0.01), DegenerateGuard = guard,
                        EnableFlips = operation == "flip", EnableCollapses = operation == "collapse",
                        EnableSplits = operation == "split", EnableRelocation = operation == "relocation" };
                    RemeshQualityResult r = pass.Compute();
                    rejected = r.RejectedByDegenerateArea;
                    return r.Flips + r.Collapses + r.Splits + r.Relocations;
                }
                int without = Run(false, out DMesh3 _, out int _);
                int with = Run(true, out DMesh3 guarded, out int rejected);
                Assert.True(without > 0, s.Name + ": " + operation + " does nothing on the patch even without the guard");
                Assert.True(with == 0, s.Name + ": " + operation + " made " + with + " operations with the guard");
                Assert.True(rejected > 0, s.Name + ": nothing was refused by the guard");
                Assert.Equal("", Invariance.Difference(input, guarded));
            }
        }

        // a triangle on the face (a, b, c) of the mesh: a, b and a point at height h above the middle of ab towards c, of
        // the given area (it lies in the face, so within any band of the reference)
        static Triangle3d SliverOnFace(DMesh3 m, int t, double area)
        {
            Index3i tv = m.GetTriangle(t);
            Vector3d a = m.GetVertex(tv.a), b = m.GetVertex(tv.b), c = m.GetVertex(tv.c);
            Vector3d ab = b - a, mid = a + 0.5 * ab;
            Vector3d up = (c - mid) - ((c - mid).Dot(ab) / ab.LengthSquared) * ab;
            double h = 2 * area / ab.Length;
            return new Triangle3d(a, b, mid + h * up.Normalized);
        }

        [Theory]
        [InlineData(0.8, false)]    // below 1e-12 diag^2: refused (kills the threshold halved)
        [InlineData(1.05, false)]   // above 1.01e-12 diag^2 but below 1.01e-12 L^2, L = diag + 2 sqrt(3) MaxDeviation (kills the growth term removed)
        [InlineData(1.2, true)]     // above both (1.01 * 1.105 = 1.116): accepted
        public void Accept_DegenerateAreaGuard_MeasuresAgainstTheLargestResultDiagonal(double k, bool accepted)
        {
            // MaxDeviation 0.05 on a sphere of radius 1 (diagonal 2 sqrt(3)): the result's bounds may grow by 2 sqrt(3) 0.05,
            // (L / diag)^2 = 1.105, so a triangle of 1.05e-12 diag^2 could be degenerate by the result's diagonal
            DMesh3 sphere = Defects.Sphere(Vector3d.Zero, 1, 6);
            var pass = new RemeshQualityPass(new DMesh3(sphere), sphere) { MaxDeviation = 0.05, PreventSelfIntersections = false };
            pass.Prepare();
            double diag = MeshRepairMetrics.TriangleBounds(sphere).DiagonalLength;
            Triangle3d tri = SliverOnFace(sphere, sphere.TriangleIndices().First(), k * 1e-12 * diag * diag);
            const int N = int.MaxValue;
            bool ok = pass.accept(new List<Index3i> { new Index3i(N - 1, N - 2, N - 3) }, new List<Triangle3d> { tri }, new HashSet<int>(),
                new List<KeyValuePair<Vector3d, Vector3d>>());
            Assert.Equal(accepted, ok);
        }

        [Fact]
        public void Accept_MeshWithASliverNearTheThreshold_KeepsItsBounds()
        {
            // a clean sphere with a sliver of 1.05e-12 of the diagonal squared (above NotCleanReason's 1e-12): a result whose
            // bounds grew by the band could make it degenerate, so no new vertex may leave the mesh's bounds; without such a
            // sliver the same triangle is accepted
            DMesh3 sphere = Defects.Sphere(Vector3d.Zero, 1, 6);
            double diag = MeshRepairMetrics.TriangleBounds(sphere).DiagonalLength;
            DMesh3 sliver = new DMesh3(sphere);
            int e = sliver.EdgeIndices().First();
            Index2i et = sliver.GetEdgeT(e);
            double area = Math.Min(sliver.GetTriArea(et.a), sliver.GetTriArea(et.b));
            Assert.Equal(MeshResult.Ok, sliver.SplitEdge(e, out DMesh3.EdgeSplitInfo info, 1.05e-12 * diag * diag / area));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(sliver));
            // a face at the vertex of largest x, that vertex moved 0.02 outwards (within the band of 0.05 of the sphere)
            int vx = sphere.VertexIndices().OrderByDescending(v => sphere.GetVertex(v).x).First();
            int tx = sphere.VtxTrianglesItr(vx).First();
            Index3i tv = sphere.GetTriangle(tx);
            Vector3d Moved(int v) => v == vx ? sphere.GetVertex(v) + new Vector3d(0.02, 0, 0) : sphere.GetVertex(v);
            var outward = new Triangle3d(Moved(tv.a), Moved(tv.b), Moved(tv.c));
            const int N = int.MaxValue;
            foreach (bool withSliver in new[] { false, true }) {
                DMesh3 m = withSliver ? sliver : sphere;
                var pass = new RemeshQualityPass(new DMesh3(m), sphere) { MaxDeviation = 0.05, PreventSelfIntersections = false };
                pass.Prepare();
                bool ok = pass.accept(new List<Index3i> { new Index3i(N - 1, N - 2, N - 3) }, new List<Triangle3d> { outward }, new HashSet<int>(),
                    new List<KeyValuePair<Vector3d, Vector3d>>());
                Assert.Equal(!withSliver, ok);
            }
        }

        [Fact]
        public void Accept_LargerReference_RaisesTheDiagonal()
        {
            // a reference 4 % larger than the mesh: new vertices may move onto it, so the guard measures against the union
            // of the bounds plus the band: (1.04 diag + 2 sqrt(3) 0.1)^2 = 1.30 diag^2 (with the margin of 1 %: 1.31); by the
            // mesh's bounds alone it would be 1.21 (1.22): a triangle of 1.27e-12 diag^2 is refused
            DMesh3 sphere = Defects.Sphere(Vector3d.Zero, 1, 6), reference = Defects.Sphere(Vector3d.Zero, 1.04, 6);
            var pass = new RemeshQualityPass(new DMesh3(sphere), reference) { MaxDeviation = 0.1, PreventSelfIntersections = false };
            pass.Prepare();
            double diag = MeshRepairMetrics.TriangleBounds(sphere).DiagonalLength;
            const int N = int.MaxValue;
            foreach (var (k, accepted) in new[] { (1.27, false), (1.4, true) }) {
                Triangle3d tri = SliverOnFace(sphere, sphere.TriangleIndices().First(), k * 1e-12 * diag * diag);
                bool ok = pass.accept(new List<Index3i> { new Index3i(N - 1, N - 2, N - 3) }, new List<Triangle3d> { tri }, new HashSet<int>(),
                    new List<KeyValuePair<Vector3d, Vector3d>>());
                Assert.True(accepted == ok, "k = " + k);
            }
        }
    }
}
