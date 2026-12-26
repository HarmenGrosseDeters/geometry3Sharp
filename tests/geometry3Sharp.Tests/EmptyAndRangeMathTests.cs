using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Empty, collapsed and out-of-range input of small helpers, the start of HashBuilder and the digits of Integrate1d (#3930, R11).
    /// </summary>
    public class EmptyAndRangeMathTests
    {
        [Fact]
        public void TransformedEmptyBox_IsEmpty()
        {
            Func<Vector3d, Vector3d> move = (v) => v + new Vector3d(1, 0, 0);
            AxisAlignedBox3d empty = new DMesh3().GetBounds();
            AxisAlignedBox3d moved = BoundsUtil.Bounds(ref empty, move);
            Assert.False(moved.Contains(new Vector3d(5, 0, 0)));
            moved.Contain(new Vector3d(2, 3, 4));       // and can be filled like Empty
            Assert.True(moved.Min == new Vector3d(2, 3, 4) && moved.Max == moved.Min);
            for (int axis = 0; axis < 3; ++axis) {
                var box = new AxisAlignedBox3d(Vector3d.Zero, 1);
                box.Min[axis] = 2;
                Assert.True(BoundsUtil.Bounds(ref box, move).Min.x > BoundsUtil.Bounds(ref box, move).Max.x);
            }

            // a point and a box are not empty
            var point = new AxisAlignedBox3d(new Vector3d(1, 2, 3));
            Assert.Equal(new Vector3d(2, 2, 3), BoundsUtil.Bounds(ref point, move).Min);
            var unit = new AxisAlignedBox3d(Vector3d.Zero, 1);
            Assert.Equal(new Vector3d(2, 1, 1), BoundsUtil.Bounds(ref unit, move).Max);
            Assert.Equal(new Vector3d(-2, -1, -1), BoundsUtil.Bounds(ref unit, (v) => -move(v)).Min);
        }

        [Fact]
        public void IndexMap_OutOfBounds_IsNotContained()
        {
            int[] map = { 5, int.MinValue };
            foreach (var dense in new[] { new IndexMap(map), new IndexMap(map, 2), new IndexMap(map, 10) }) {
                Assert.True(dense.Contains(0));
                foreach (int i in new[] { 1, 2, 5, 100, -1, int.MinValue, int.MaxValue })
                    Assert.False(dense.Contains(i), $"{i}");
            }
            Assert.True(new IndexMap(new[] { 5, 6 }).Contains(1));      // the last one
            Assert.False(new IndexMap(new[] { 5, 6 }, 1).Contains(1));
            Assert.False(new IndexMap(0, 0).Contains(0));       // of an empty mesh
            Assert.False(new IndexMap(false, 0).Contains(0));

            var sparse = new IndexMap(true);
            sparse[70000] = 1;
            Assert.True(sparse.Contains(70000) && !sparse.Contains(0) && !sparse.Contains(-1));
            var bounded = new IndexMap(100000, 1);
            bounded[70000] = 1;
            Assert.True(bounded.Contains(70000) && !bounded.Contains(100000) && !bounded.Contains(-1));
        }

        [Fact]
        public void HashBuilder_StartsAtTheOffsetBasis()
        {
            Assert.Equal(unchecked((int)2166136261), new HashBuilder().Hash);
            Assert.Equal(7, new HashBuilder(7).Hash);
            var seen = new HashSet<int>();
            for (int zeros = 0; zeros < 10; ++zeros) {
                var hash = new HashBuilder();
                for (int i = 0; i < zeros; ++i)
                    hash.Add(0);
                Assert.True(seen.Add(hash.Hash), $"{zeros} zeros");
            }
        }

        [Fact]
        public void Romberg_OrdersAbove16_AddDigits()
        {
            // the error of the square root falls by about 2^1.5 per order: 1.2e-8 at 16, 1.8e-10 at 20
            double last = 1;
            foreach (int order in new[] { 12, 14, 16, 17, 18, 19, 20 }) {
                double error = Math.Abs(Integrate1d.RombergIntegral(order, 0, 1, (x, d) => Math.Sqrt(x), null) - 2.0 / 3.0);
                Assert.True(error < 0.4 * last, $"order {order}: {error} after {last}");
                last = error;
            }
            Assert.True(last < 1e-9);
            Assert.Equal(Math.E - 1, Integrate1d.RombergIntegral(18, 0, 1, (x, d) => Math.Exp(x), null), 13);
        }

        [Fact]
        public void GaussianQuadrature_IsExactToDegree9()
        {
            for (int degree = 0; degree <= 9; ++degree) {
                double exact = (Math.Pow(3, degree + 1) - Math.Pow(-1, degree + 1)) / (degree + 1);
                double result = Integrate1d.GaussianQuadrature(-1, 3, (x, d) => Math.Pow(x, degree), null);
                Assert.True(Math.Abs(result - exact) <= 4e-15 * exact, $"degree {degree}: {result:R} instead of {exact:R}");
            }
        }

        // three collapsed triangles on lines
        static DMesh3 Collapsed(Vector3d at, double size)
        {
            var mesh = new DMesh3();
            foreach (Vector3d dir in new[] { Vector3d.AxisX, new Vector3d(1, 2, 3), new Vector3d(-3, 1, 0) }) {
                int a = mesh.AppendVertex(at), b = mesh.AppendVertex(at + size * dir), c = mesh.AppendVertex(at + 2 * size * dir);
                mesh.AppendTriangle(a, b, c);
            }
            return mesh;
        }

        [Fact]
        public void WindingCoefficients_WithoutArea_AreZero()
        {
            Vector3d q = new Vector3d(0, 0, 50);
            foreach (Similarity sim in Similarity.All()) {
                DMesh3 mesh = Collapsed(Vector3d.Zero, 1);
                MeshTransforms.PerVertexTransform(mesh, sim.Apply);
                foreach (int v in mesh.VertexIndices().Where((v) => v % 3 == 2))      // exactly on the line after the rounding
                    mesh.SetVertex(v, mesh.GetVertex(v - 1));
                Vector3d at = sim.Apply(q);
                foreach (bool cached in new[] { false, true }) {
                    Vector3d p = Vector3d.Zero, order1 = Vector3d.One; Matrix3d order2 = Matrix3d.Identity; double r = 5;
                    FastTriWinding.ComputeCoeffs(mesh, mesh.TriangleIndices(), ref p, ref r, ref order1, ref order2, cached ? new MeshTriInfoCache(mesh) : null);
                    Assert.True(order1 == Vector3d.Zero && order2.InnerProduct(ref order2) == 0, $"{sim}");
                    Assert.Equal(0, FastTriWinding.EvaluateOrder1Approx(ref p, ref order1, ref at));
                    Assert.Equal(0, FastTriWinding.EvaluateOrder2Approx(ref p, ref order1, ref order2, ref at));
                    Vector3d average = Vector3d.Zero;
                    foreach (int t in mesh.TriangleIndices())
                        average += mesh.GetTriCentroid(t) / 3;
                    Assert.True(p.Distance(average) <= 1e-14 * (average.Length + r), $"{sim}: {p} {average}");
                    // the ball holds the triangles
                    Assert.True(mesh.Vertices().All((v) => v.Distance(p) <= r) && mesh.CachedBounds.Contains(p) && r <= mesh.CachedBounds.DiagonalLength, $"{sim}: {p} {r}");
                }

                var points = new DMesh3(true);
                foreach (Vector3d v in Collapsed(Vector3d.Zero, 1).Vertices())
                    points.AppendVertex(new NewVertexInfo(sim.Apply(v), Vector3f.AxisZ));
                Vector3d pp = Vector3d.Zero, o1 = Vector3d.One; Matrix3d o2 = Matrix3d.Identity; double pr = 5;
                FastPointWinding.ComputeCoeffs(points, points.VertexIndices(), new double[points.MaxVertexID], ref pp, ref pr, ref o1, ref o2);
                Assert.Equal(0, FastPointWinding.EvaluateOrder2Approx(ref pp, ref o1, ref o2, ref at));
                Assert.True(points.Vertices().All((v) => v.Distance(pp) <= pr) && pr <= points.CachedBounds.DiagonalLength, $"{sim}: {pp} {pr}");
            }

            // nothing at all
            Vector3d none = Vector3d.One, n1 = Vector3d.One; Matrix3d n2 = Matrix3d.Identity; double nr = 5;
            FastTriWinding.ComputeCoeffs(new DMesh3(), new int[0], ref none, ref nr, ref n1, ref n2);
            Assert.True(none == Vector3d.Zero && nr == 0 && FastTriWinding.EvaluateOrder2Approx(ref none, ref n1, ref n2, ref q) == 0);
            FastPointWinding.ComputeCoeffs(new DMesh3(true), new int[0], new double[0], ref none, ref nr, ref n1, ref n2);
            Assert.True(none == Vector3d.Zero && nr == 0 && FastPointWinding.EvaluateOrder2Approx(ref none, ref n1, ref n2, ref q) == 0);
        }

        [Fact]
        public void WindingCoefficients_OfATinyMesh_AreThoseOfTheLargeOne()
        {
            var sphere = new Sphere3Generator_NormalizedCube() { Radius = 1, EdgeVertices = 6 }.Generate().MakeDMesh();
            double scale = Math.Pow(2, -40);
            var tiny = new DMesh3(sphere);
            MeshTransforms.Scale(tiny, scale);
            Vector3d q = new Vector3d(1, 2, 5), qTiny = scale * q;
            foreach (var (cached, count) in new[] { (false, 80), (true, 80), (false, 1), (true, 1) }) {
                int[] half = sphere.TriangleIndices().Where((t) => sphere.GetTriCentroid(t).z > 0).Take(count).ToArray();
                Vector3d p = Vector3d.Zero, o1 = p, pt = p, o1t = p; Matrix3d o2 = Matrix3d.Zero, o2t = o2; double r = 0, rt = 0;
                FastTriWinding.ComputeCoeffs(sphere, half, ref p, ref r, ref o1, ref o2, cached ? new MeshTriInfoCache(sphere) : null);
                FastTriWinding.ComputeCoeffs(tiny, half, ref pt, ref rt, ref o1t, ref o2t, cached ? new MeshTriInfoCache(tiny) : null);
                double large = FastTriWinding.EvaluateOrder2Approx(ref p, ref o1, ref o2, ref q), small = FastTriWinding.EvaluateOrder2Approx(ref pt, ref o1t, ref o2t, ref qTiny);
                Assert.True(Math.Abs(large) > 1e-5 && Math.Abs(small - large) < 1e-15 && Math.Abs(rt / scale - r) < 1e-15, $"{cached}: {small} {large}");
                if (cached == false)
                    Assert.True(small == large && scale * p == pt);
            }
        }

        [Fact]
        public void FastWindingNumber_WithACollapsedPart_IsThatOfTheRest()
        {
            var sphere = new Sphere3Generator_NormalizedCube() { Radius = 1, EdgeVertices = 8 }.Generate().MakeDMesh();
            var mesh = new DMesh3(sphere);
            for (int i = 0; i < 200; ++i)
                MeshEditor.Append(mesh, Collapsed(new Vector3d(5 + 0.01 * i, 0.02 * i, 0), 0.01));
            var tree = new DMeshAABBTree3(mesh, true);
            var alone = new DMeshAABBTree3(sphere, true);
            tree.FastWindingNumber(Vector3d.Zero);
            for (int b = 0; b < tree.BoxCountForTests; ++b) {
                if (tree.TryGetFastWindingCoefficients(b, out Vector3d c, out double r, out Vector3d o1, out Matrix3d o2))
                    Assert.True(c.IsFinite && !double.IsNaN(r), $"box {b}: {c} {r}");
            }
            var random = new Random(2);
            for (int i = 0; i < 300; ++i) {
                Vector3d q = new Vector3d(-2 + 10 * random.NextDouble(), -2 + 6 * random.NextDouble(), -2 + 4 * random.NextDouble());
                double exact = alone.WindingNumber(q);
                Assert.True(Math.Abs(tree.FastWindingNumber(q) - exact) < 0.1, $"{q}: {tree.FastWindingNumber(q)} {exact}");
            }
        }
    }
}
