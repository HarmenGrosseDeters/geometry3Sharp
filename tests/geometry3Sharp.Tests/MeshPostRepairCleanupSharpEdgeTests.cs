using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The edge of a wedge thinner than 180 - FoldAngleDeg degrees is no folded triangle: MeshPostRepairCleanup took it for one and flipped it, which cut the
    /// wedge off and left a small wall (up to 0.33 m on mine terrain), reported as clean by MeshRobustRepair
    /// </summary>
    public class MeshPostRepairCleanupSharpEdgeTests
    {
        // a body that runs out into a thin wedge at x = 0. teeth: how far the points of its edge stand back in turn (0: a straight edge)
        static DMesh3 Wedge(double height, double teeth, Random rnd)
        {
            const int n = 8;
            var m = new DMesh3();
            int[,] top = new int[n + 1, n + 1], bottom = new int[n + 1, n + 1];
            for (int i = 0; i <= n; ++i)
                for (int j = 0; j <= n; ++j) {
                    double x = (i == 0 ? 0 : i - 0.7) + teeth * ((j * 7) % 3), z = 0.05 * x + 0.02 * j;
                    bottom[i, j] = m.AppendVertex(new Vector3d(x, j, z));
                    top[i, j] = i == 0 ? bottom[i, j] : m.AppendVertex(new Vector3d(x, j, z + height + (i - 1) * 0.05 + (i > 1 ? 0.01 * rnd.Next(3) : 0)));
                }
            void triangle(int a, int b, int c) { if (a != b && b != c && a != c) m.AppendTriangle(a, b, c); }
            void quad(int a, int b, int c, int d) { triangle(a, b, c); triangle(a, c, d); }
            for (int i = 0; i < n; ++i)
                for (int j = 0; j < n; ++j) {
                    quad(top[i, j], top[i + 1, j], top[i + 1, j + 1], top[i, j + 1]);
                    quad(bottom[i, j], bottom[i, j + 1], bottom[i + 1, j + 1], bottom[i + 1, j]);
                }
            for (int i = 0; i < n; ++i) {
                quad(bottom[i, 0], bottom[i + 1, 0], top[i + 1, 0], top[i, 0]);
                quad(bottom[i, n], top[i, n], top[i + 1, n], bottom[i + 1, n]);
                quad(bottom[n, i], bottom[n, i + 1], top[n, i + 1], top[n, i]);
            }
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
            return m;
        }

        // the triangles as sorted corners, so that ids do not count
        static List<string> Surface(DMesh3 m)
        {
            return m.TriangleIndices().Select(t => {
                Index3i v = m.GetTriangle(t);
                string[] p = { m.GetVertex(v.a).ToString("R"), m.GetVertex(v.b).ToString("R"), m.GetVertex(v.c).ToString("R") };
                int s = Array.IndexOf(p, p.OrderBy(x => x, StringComparer.Ordinal).First());
                return p[s] + " | " + p[(s + 1) % 3] + " | " + p[(s + 2) % 3];
            }).OrderBy(s => s, StringComparer.Ordinal).ToList();
        }

        static int Folds(DMesh3 m)
        {
            return m.EdgeIndices().Count(e => { Index2i t = m.GetEdgeT(e); return m.GetTriNormal(t.a).Dot(m.GetTriNormal(t.b)) < Math.Cos(175 * MathUtil.Deg2Rad); });
        }

        /// <summary> the edge of a wedge, and with the triangles turned round that of a gap, is not touched; compute twice on one instance </summary>
        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void TheEdgeOfAThinWedge_Stays(string frame)
        {
            foreach (double teeth in new[] { 0, 0.2, 0.4 })
                foreach (bool gap in new[] { false, true }) {
                    DMesh3 m = Invariance.Transformed(Wedge(0.01, teeth, new Random(3)), Similarity.ByName(frame));
                    if (gap) m.ReverseOrientation();
                    Assert.True(Folds(m) >= 8);
                    List<string> before = Surface(m);
                    var cleanup = new MeshPostRepairCleanup(m) { ReferenceDiagonal = m.CachedBounds.DiagonalLength };
                    for (int k = 0; k < 2; ++k) {
                        cleanup.Apply();
                        Assert.Equal(0, cleanup.FixedFolds);
                    }
                    if (gap)
                        continue;       // (a closed body that is inside out is turned by the cleanup)
                    Assert.Equal(before, Surface(m));
                }
        }

        /// <summary> triangles of a body with a wedge turned over: they are turned back, and the wedge is whole </summary>
        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void ARepairedBody_KeepsItsWedge(string frame)
        {
            foreach (int seed in new[] { 0, 5 }) {
                var rnd = new Random(seed);
                DMesh3 good = Invariance.Transformed(Wedge(0.016, 0.2, rnd), Similarity.ByName(frame)), input = new DMesh3();
                foreach (int v in good.VertexIndices())
                    input.AppendVertex(good.GetVertex(v));
                foreach (int t in good.TriangleIndices()) {
                    Index3i q = good.GetTriangle(t);
                    if (rnd.Next(20) == 0) q = new Index3i(q.a, q.c, q.b);
                    if (input.AppendTriangle(q) < 0)
                        input.AppendTriangle(input.AppendVertex(input.GetVertex(q.a)), input.AppendVertex(input.GetVertex(q.b)), input.AppendVertex(input.GetVertex(q.c)));
                }
                var repair = new MeshRobustRepair(input);
                Assert.True(repair.Apply(), repair.ResultReason);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(repair.Mesh));
                Assert.Equal(Surface(good), Surface(repair.Mesh));
            }
        }

        /// <summary> a triangle turned over in a surface has folds that bend both ways: its edge is flipped as before, however thick the fold </summary>
        [Theory]
        [InlineData(1e-9)]
        [InlineData(0.001)]
        [InlineData(0.01)]
        public void ASurfaceThatRunsForthBackAndForth_IsUnfolded(double thick)
        {
            foreach (Similarity sim in Similarity.All()) {
                var m = new DMesh3();
                int a = m.AppendVertex(new Vector3d(0, 0, 0)), b = m.AppendVertex(new Vector3d(1, 0, 0)), c = m.AppendVertex(new Vector3d(0.5, 0.2, thick)), d = m.AppendVertex(new Vector3d(0.5, 1, 0));
                m.AppendTriangle(a, c, b);
                m.AppendTriangle(a, b, d);
                m.AppendTriangle(b, c, m.AppendVertex(new Vector3d(0.7, -0.5, 6 * thick)));
                m = Invariance.Transformed(m, sim);
                var cleanup = new MeshPostRepairCleanup(m);
                cleanup.Apply();
                Assert.Equal(1, cleanup.FixedFolds);
                Assert.Equal(DMesh3.InvalidID, m.FindEdge(a, b));
                Assert.NotEqual(DMesh3.InvalidID, m.FindEdge(c, d));
                Assert.Equal(0, m.EdgeIndices().Count(e => m.IsBoundaryEdge(e) == false && m.GetTriNormal(m.GetEdgeT(e).a).Dot(m.GetTriNormal(m.GetEdgeT(e).b)) < 0));
            }
        }

        /// <summary> two triangles that lie on each other within the resolution of the cleanup bend neither way and are flipped as before </summary>
        [Fact]
        public void AFlatFold_IsUnfolded_AndAThickOneIsAWedge()
        {
            foreach (double thick in new[] { 0, 1e-8, 1e-6, 1e-3 }) {
                var m = new DMesh3();
                int a = m.AppendVertex(new Vector3d(0, 0, 0)), b = m.AppendVertex(new Vector3d(1, 0, 0)), c = m.AppendVertex(new Vector3d(0.5, 0.2, thick)), d = m.AppendVertex(new Vector3d(0.5, 1, 0));
                m.AppendTriangle(a, c, b);
                m.AppendTriangle(a, b, d);
                var cleanup = new MeshPostRepairCleanup(m);
                cleanup.Apply();
                Assert.Equal(thick < 1e-5 ? 1 : 0, cleanup.FixedFolds);
            }
        }
    }
}
