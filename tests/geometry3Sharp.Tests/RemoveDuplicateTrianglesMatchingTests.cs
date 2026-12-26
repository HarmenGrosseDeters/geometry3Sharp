using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #1816: two triangles are duplicates if some one-to-one matching of their corners has every pair within VertexTolerance; the
    /// first partner within tolerance for a corner is not always the one that lets the other two match.
    /// </summary>
    public class RemoveDuplicateTrianglesMatchingTests
    {
        // Corners (0,0) and (0,4) of the first triangle; the second has (-0.5,0), (0.4,0), (0,4). Both (-0.5,0) and (0.4,0) are within 1 of
        // (0,0). The old code took the first partner found, (-0.5,0), after which b = (-1.2,0) is too far (1.6) from the remaining
        // (0.4,0): the matching a-(0.4,0), b-(-0.5,0), c-c (distances 0.4, 0.7, 0) was never tried
        static DMesh3 Wedges(double extra = 0)
        {
            var mesh = new DMesh3();
            int V(double x, double y) => mesh.AppendVertex(new Vector3d(x, y, 0));
            mesh.AppendTriangle(V(0, 0), V(-1.2, 0), V(0, 4));
            mesh.AppendTriangle(V(-0.5, 0), V(0.4 + extra, 0), V(0, 4));
            return mesh;
        }

        [Fact]
        public void ShadowedMatching_IsFound()
        {
            DMesh3 mesh = Wedges();
            var op = new RemoveDuplicateTriangles(mesh) { VertexTolerance = 1, CheckOrientation = false };
            Assert.True(op.Apply());
            Assert.Equal(1, op.Removed);
            Assert.Equal(1, mesh.TriangleCount);
            Assert.True(mesh.IsTriangle(0));          // the lowest id remains
        }

        [Fact]
        public void ShadowedMatching_InTheOrderOfTheIssue_KeepsTheLowestId()
        {
            // the order of #1816: the old code deleted triangle 0 here (the matching was found only from the other triangle)
            var mesh = new DMesh3();
            int V(double x, double y) => mesh.AppendVertex(new Vector3d(x, y, 0));
            mesh.AppendTriangle(V(0, 0), V(-1.2, 0), V(0, 4));
            mesh.AppendTriangle(V(0, 4), V(-0.5, 0), V(0.4, 0));
            var op = new RemoveDuplicateTriangles(mesh) { VertexTolerance = 1, CheckOrientation = false };
            Assert.True(op.Apply());
            Assert.Equal(1, op.Removed);
            Assert.True(mesh.IsTriangle(0));
            Assert.False(mesh.IsTriangle(1));
        }

        [Fact]
        public void CornerOutsideTheTolerance_KeepsBoth()
        {
            DMesh3 mesh = Wedges(extra: 0.7);          // 0 ~ 1.1 is now farther than 1: no matching
            var op = new RemoveDuplicateTriangles(mesh) { VertexTolerance = 1, CheckOrientation = false };
            op.Apply();
            Assert.Equal(0, op.Removed);
            Assert.Equal(2, mesh.TriangleCount);
        }

        static readonly int[][] Perms = {
            new[] { 0, 1, 2 }, new[] { 0, 2, 1 }, new[] { 1, 0, 2 }, new[] { 1, 2, 0 }, new[] { 2, 0, 1 }, new[] { 2, 1, 0 } };

        [Fact]
        public void EveryCornerAssignment_IsAMatch_AndOneCornerOutsideTheToleranceIsNot()
        {
            Vector3d[] p = { new Vector3d(0, 0, 0), new Vector3d(4, 0, 0), new Vector3d(0, 4, 0) };
            foreach (int[] perm in Perms)
                for (int bad = -1; bad < 3; ++bad) {          // -1: all within the tolerance (exact copy, plus a small shift)
                    var mesh = new DMesh3();
                    mesh.AppendTriangle(mesh.AppendVertex(p[0]), mesh.AppendVertex(p[1]), mesh.AppendVertex(p[2]));
                    var q = new Vector3d[3];
                    for (int k = 0; k < 3; ++k)
                        q[k] = p[perm[k]] + new Vector3d(0.01, 0, 0) + (k == bad ? new Vector3d(0, 0.2, 0) : Vector3d.Zero);
                    mesh.AppendTriangle(mesh.AppendVertex(q[0]), mesh.AppendVertex(q[1]), mesh.AppendVertex(q[2]));
                    var op = new RemoveDuplicateTriangles(mesh) { VertexTolerance = 0.1, CheckOrientation = false };
                    op.Apply();
                    Assert.True(op.Removed == (bad < 0 ? 1 : 0), $"perm {string.Join("", perm)}, bad corner {bad}: removed {op.Removed}");
                    // (the lowest id remains: a matching found only from the other triangle's side would remove it instead)
                    Assert.True(mesh.IsTriangle(0), $"perm {string.Join("", perm)}, bad corner {bad}: triangle 0 removed");
                }
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void ShadowedMatching_SameResultUnderSimilarity(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 m0 = Wedges();
            var d0 = new RemoveDuplicateTriangles(m0) { VertexTolerance = 1, CheckOrientation = false };
            d0.Apply();
            DMesh3 m = Invariance.Transformed(Wedges(), s);
            var d = new RemoveDuplicateTriangles(m) { VertexTolerance = s.ApplyLength(1), CheckOrientation = false };
            d.Apply();
            Assert.Equal(1, d.Removed);
            Assert.Equal(d0.Removed, d.Removed);
            Assert.Equal(m0.TriangleCount, m.TriangleCount);
            if (s.IsExact)
                Assert.Equal("", Invariance.Difference(m0, Invariance.MappedBack(m, s)));
        }

        [Fact]
        public void Apply_Twice_RemovesNothingTheSecondTime()
        {
            DMesh3 mesh = Wedges();
            var op = new RemoveDuplicateTriangles(mesh) { VertexTolerance = 1, CheckOrientation = false };
            op.Apply();
            Assert.Equal(1, op.Removed);
            op.Apply();
            Assert.Equal(0, op.Removed);
            Assert.Equal(1, mesh.TriangleCount);
        }

        // a soup of the triangles of m, some of them several times, each copy from another corner on and some of them reversed
        static DMesh3 Soup(DMesh3 m, Similarity s, Random random, out int copies)
        {
            var soup = new DMesh3();
            copies = 0;
            for (int round = 0; round < 3; ++round)
                foreach (int tid in m.TriangleIndices()) {
                    if (round > 0 && random.Next(2) == 0)
                        continue;
                    Index3i t = m.GetTriangle(tid);
                    int turn = random.Next(3);
                    Vector3d[] p = Enumerable.Range(0, 3).Select(k => s.Apply(m.GetVertex(t[(k + turn) % 3]))).ToArray();
                    soup.AppendTriangle(soup.AppendVertex(p[0]), soup.AppendVertex(p[1]), soup.AppendVertex(p[2]));
                    if (round > 0) copies++;
                }
            return soup;
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void ToleranceZero_RemovesExactCopies(string frame)
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube { Radius = 1.3, EdgeVertices = 7 }.Generate().MakeDMesh();
            DMesh3 soup = Soup(m, Similarity.ByName(frame), new Random(5), out int copies);
            var op = new RemoveDuplicateTriangles(soup) { VertexTolerance = 0 };
            Assert.True(op.Apply());
            Assert.Equal(0, op.EffectiveVertexTolerance);
            Assert.Equal(copies, op.Removed);
            Assert.Equal(Enumerable.Range(0, m.TriangleCount), soup.TriangleIndices());       // (the first of each)
            Assert.Equal(3 * m.TriangleCount, soup.VertexCount);
            Assert.True(op.Apply());
            Assert.Equal(0, op.Removed);
        }

        [Fact]
        public void ToleranceZero_WithoutAUsableNormal_TellsTheSidesApart()
        {
            // (thin, without area though the corners differ, tiny and huge: the normal is rounding or zero, the order of the corners is not)
            Vector3d a = new Vector3d(0.1, 0.2, 0.3), b = new Vector3d(1.1, 0.7, 0.4);
            foreach (Vector3d[] t in new[] {
                new[] { a, b, 0.5 * (a + b) + new Vector3d(0, 1e-16, 0) }, new[] { a, b, a + 2 * (b - a) }, new[] { Vector3d.Zero, Vector3d.AxisX, 2 * Vector3d.AxisX },
                new[] { 1e-200 * a, 1e-200 * b, 1e-200 * Vector3d.AxisZ }, new[] { 1e200 * a, 1e200 * b, 1e200 * Vector3d.AxisZ } })
                foreach (bool checkOrientation in new[] { true, false }) {
                    var m = new DMesh3();
                    for (int k = 0; k < 6; ++k)
                        m.AppendTriangle(m.AppendVertex(t[k % 3]), m.AppendVertex(t[(k + 1 + k / 3) % 3]), m.AppendVertex(t[(k + 2 - k / 3) % 3]));
                    var op = new RemoveDuplicateTriangles(m) { VertexTolerance = 0, CheckOrientation = checkOrientation };
                    Assert.True(op.Apply());
                    Assert.Equal(checkOrientation ? new[] { 0, 3 } : new[] { 0 }, m.TriangleIndices().ToArray());
                }
            // two or three corners at one point: no sides
            foreach (Vector3d c in new[] { a, b }) {
                var m = new DMesh3();
                foreach (Vector3d[] t in new[] { new[] { a, b, c }, new[] { b, a, c }, new[] { c, a, b }, new[] { a, c, b } })
                    m.AppendTriangle(m.AppendVertex(t[0]), m.AppendVertex(t[1]), m.AppendVertex(t[2]));
                var op = new RemoveDuplicateTriangles(m) { VertexTolerance = 0 };
                Assert.True(op.Apply());
                Assert.Equal(3, op.Removed);
            }
        }

        [Fact]
        public void ToleranceZero_KeepsTheOtherSide_AndTrianglesNearby()
        {
            Vector3d a = new Vector3d(0.1, 0.2, 0), b = new Vector3d(1.3, 0.1, 0), c = new Vector3d(0.7, 0.9, 0);
            foreach (bool checkOrientation in new[] { true, false }) {
                var m = new DMesh3();
                Action<Vector3d, Vector3d, Vector3d> add = (p, q, r) => m.AppendTriangle(m.AppendVertex(p), m.AppendVertex(q), m.AppendVertex(r));
                add(a, b, c);
                add(b, a, c);                                           // the other side
                add(c, a, b);                                           // copies of the two
                add(new Vector3d(1.3, 0.1, -0.0), c, a);
                add(a, c, b);
                add(a, b, new Vector3d(0.7, 0.9 + 1.2e-16, 0));     // one ulp away
                add(a, b, b);                                           // two corners in common with the first, the third twice
                var op = new RemoveDuplicateTriangles(m) { VertexTolerance = 0, CheckOrientation = checkOrientation };
                Assert.True(op.Apply());
                Assert.Equal(checkOrientation ? new[] { 0, 1, 5, 6 } : new[] { 0, 5, 6 }, m.TriangleIndices().ToArray());
                Assert.Equal(checkOrientation ? 3 : 4, op.Removed);
            }
        }
    }
}
