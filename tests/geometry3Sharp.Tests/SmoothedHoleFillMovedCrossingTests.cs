using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #4376: around the edge of a thin wedge the remeshed region can vanish, while the edge beside the hole is pulled through the other side. FillTriangles was empty
    // then, so nothing was checked, and a mesh that crosses itself came back as a success
    public class SmoothedHoleFillMovedCrossingTests
    {
        // a wedge with its sharp edge along x, n x k cells on each side with random diagonals, and a hole across that edge around 'at'
        static DMesh3 Wedge(double degrees, int n, int k, double at, double hole, int seed)
        {
            var random = new Random(seed);
            double h = Math.Tan(degrees * Math.PI / 360);
            var m = new DMesh3();
            var id = new int[2, n + 1, k + 1];
            for (int side = 0; side < 2; ++side)
                for (int i = 0; i <= n; ++i)
                    for (int j = 0; j <= k; ++j)
                        id[side, i, j] = side == 1 && j == 0 ? id[0, i, 0] : m.AppendVertex(new Vector3d(2.0 * i / n, (double)j / k, (side == 0 ? h : -h) * j / k));
            void Triangle(int a, int b, int c, bool turned)
            {
                if (a != b && b != c && c != a) m.AppendTriangle(a, turned ? c : b, turned ? b : c);
            }
            void Quad(int a, int b, int c, int d, bool turned, bool other = false)
            {
                if (other) { Triangle(b, c, d, turned); Triangle(b, d, a, turned); }
                else { Triangle(a, b, c, turned); Triangle(a, c, d, turned); }
            }
            for (int side = 0; side < 2; ++side)
                for (int i = 0; i < n; ++i)
                    for (int j = 0; j < k; ++j) Quad(id[side, i, j], id[side, i + 1, j], id[side, i + 1, j + 1], id[side, i, j + 1], side == 1, random.Next(2) == 0);
            for (int i = 0; i < n; ++i) Quad(id[0, i, k], id[0, i + 1, k], id[1, i + 1, k], id[1, i, k], false);
            for (int j = 0; j < k; ++j) {
                Quad(id[0, 0, j], id[0, 0, j + 1], id[1, 0, j + 1], id[1, 0, j], false);
                Quad(id[0, n, j], id[0, n, j + 1], id[1, n, j + 1], id[1, n, j], true);
            }
            foreach (int t in m.TriangleIndices().ToArray())
                if (m.GetTriCentroid(t).Distance(new Vector3d(at, 0, 0)) < hole) m.RemoveTriangle(t, true, false);
            return new DMesh3(m, true);
        }

        static SmoothedHoleFill Fill(DMesh3 m, double length, bool keep) =>
            new SmoothedHoleFill(m, Assert.Single(new MeshBoundaryLoops(m))) { TargetEdgeLength = length, KeepSurroundings = keep };

        static void AssertFilledOrAsBefore(DMesh3 before, DMesh3 m, bool filled)
        {
            if (filled) Assert.Equal("", MeshRobustRepair.NotCleanReason(m, true));
            else {
                Assert.Equal(before.Vertices(), m.Vertices());
                Assert.Equal(before.TriangleIndices().Select(before.GetTriangle), m.TriangleIndices().Select(m.GetTriangle));
            }
        }

        // the first two with the default options
        [Theory]
        [InlineData(0.7, 8, 9, 1, 0.39, 70, true)] [InlineData(0.7, 7, 6, 0.75, 0.23, 1586, true)]
        [InlineData(1, 6, 6, 1.22, 0.41, 1749, false)] [InlineData(0.8, 7, 6, 1.18, 0.23, 2503, false)]
        public void AFillThatPullsTheMeshThroughItself_IsNotTaken(double degrees, int n, int k, double at, double hole, int seed, bool keep)
        {
            DMesh3 m = Wedge(degrees, n, k, at, hole, seed), before = new DMesh3(m);
            Assert.False(MeshRepairMetrics.HasSelfIntersections(m));
            SmoothedHoleFill f = Fill(m, 3.0 / n, keep);
            bool filled = f.Apply();
            AssertFilledOrAsBefore(before, m, filled);
            Assert.Equal(!filled, f.FillCrossedMesh);
            Assert.False(f.RestoreIncomplete);
        }

        [Fact]
        public void TheReason_IsThatOfTheLastRun()
        {
            DMesh3 m = Wedge(0.7, 8, 9, 1, 0.39, 70), other = Wedge(0.9, 10, 9, 1.28, 0.38, 30);
            SmoothedHoleFill f = Fill(m, 3.0 / 8, true);
            Assert.False(f.Apply());
            Assert.True(f.FillCrossedMesh);
            f.Mesh = other; f.FillLoop = Assert.Single(new MeshBoundaryLoops(other)); f.TargetEdgeLength = 0.3;
            Assert.True(f.Apply());
            Assert.False(f.FillCrossedMesh);
        }

        public static IEnumerable<object[]> Frames() => Similarity.Names();

        [Theory]
        [MemberData(nameof(Frames))]
        public void InEveryFrame(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 m = Invariance.Transformed(Wedge(0.7, 7, 6, 0.75, 0.23, 1586), s), before = new DMesh3(m);
            AssertFilledOrAsBefore(before, m, Fill(m, s.Scale * 3 / 7, true).Apply());
        }

        // here the region vanishes as well, but nothing crosses: the fill is right and stays
        [Theory]
        [MemberData(nameof(Frames))]
        public void AFillThatOnlyMovesTheMesh_IsKept(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 m = Invariance.Transformed(Wedge(0.9, 10, 9, 1.28, 0.38, 30), s);
            SmoothedHoleFill f = Fill(m, s.Scale * 3 / 10, true);
            Assert.True(f.Apply());
            Assert.Empty(f.FillTriangles);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m, true));
        }

        // a body that stands through the wedge from the start: a box, the same box as single triangles, a plate of small triangles
        static DMesh3 Body(int kind, double x, double y)
        {
            var size = new Vector3d(0.01, 0.01, 0.1);
            MeshGenerator g = kind < 2
                ? new TrivialBox3Generator { Box = new Box3d(new Vector3d(x, y, 0), size), NoSharedVertices = kind == 1 }
                : new GridBox3Generator { Box = new Box3d(new Vector3d(x, y, 0), new Vector3d(0.01, 0.3, 0.1)), EdgeVertices = 12, NoSharedVertices = false };
            g.Generate();
            return g.MakeDMesh();
        }

        // true if a triangle that the fill added or moved intersects another one: by position, not by id
        static bool TheFillCrosses(DMesh3 before, DMesh3 m)
        {
            string Key(DMesh3 mesh, int t) => string.Join(" ", Enumerable.Range(0, 3).Select(j => mesh.GetVertex(mesh.GetTriangle(t)[j])).Select(v => $"{v.x:R},{v.y:R},{v.z:R}").OrderBy(v => v, StringComparer.Ordinal));
            var old = new HashSet<string>(before.TriangleIndices().Select(t => Key(before, t)));
            return MeshRepairMetrics.SelfIntersectionPairs(m).Any(p => !old.Contains(Key(m, p.a)) || !old.Contains(Key(m, p.b)));
        }

        // The fill pulls the wedge through its other side, body or not. At (1, 0.55) and (0.1, 0.1) the body crosses what the fill moves or takes away, and at (0.1, 0.9)
        // nothing that it touches: the crossing with the other side is a new one in all three (#4383)
        [Theory]
        [InlineData(0, 1, 0.55)] [InlineData(0, 0.1, 0.1)] [InlineData(0, 0.1, 0.9)]
        [InlineData(1, 1, 0.55)] [InlineData(2, 1, 0.55)]
        public void ANewCrossing_IsRefused_AlsoWhereABodyCrossesTheMeshBefore(int kind, double x, double y)
        {
            DMesh3 m = Wedge(0.7, 8, 9, 1, 0.39, 70);
            int[] rim = Assert.Single(new MeshBoundaryLoops(m)).Vertices;
            new MeshEditor(m).AppendMesh(Body(kind, x, y));
            Assert.True(MeshRepairMetrics.HasSelfIntersections(m));
            DMesh3 before = new DMesh3(m);
            var f = new SmoothedHoleFill(m, EdgeLoop.FromVertices(m, rim)) { TargetEdgeLength = 3.0 / 8 };
            Assert.False(f.Apply());
            Assert.True(f.FillCrossedMesh);
            AssertFilledOrAsBefore(before, m, false);
        }

        // The fill of this wedge is right, and it moves the mesh. A body that stood through it before is no reason to refuse it, wherever it stands and whatever
        // triangle of it is crossed afterwards. Where the fill moved a triangle that crosses the body, FillCrossedMesh says so
        [Theory]
        [InlineData(0)] [InlineData(1)] [InlineData(2)]
        public void AnOldCrossing_IsNoReasonToRefuse_ButIsNamed(int kind)
        {
            int named = 0, all = 0;
            for (int i = 0; i < 9; ++i)
                for (int j = 0; j < 6; ++j) {
                    DMesh3 m = Wedge(0.9, 10, 9, 1.28, 0.38, 30);
                    int[] rim = Assert.Single(new MeshBoundaryLoops(m)).Vertices;
                    new MeshEditor(m).AppendMesh(Body(kind, 0.83 + 0.1 * i, 0.03 + 0.13 * j));
                    if (!MeshRepairMetrics.HasSelfIntersections(m)) continue;       // (the body stands in the hole)
                    DMesh3 before = new DMesh3(m);
                    var f = new SmoothedHoleFill(m, EdgeLoop.FromVertices(m, rim)) { TargetEdgeLength = 0.3 };
                    Assert.True(f.Apply());
                    Assert.Equal(TheFillCrosses(before, m), f.FillCrossedMesh);
                    if (f.FillCrossedMesh) named++;
                    all++;
                }
            Assert.InRange(named, 1, all - 1);
        }

        // The same with a body that is crossed at other triangles after the fill than before: a sphere of small triangles, and a tetrahedron of single triangles, which
        // only their places connect
        [Theory]
        [InlineData(4.331515904111563, 11, 5, 1.481323457779979, 0.24214385028097027, 102222, 0.2, 50.0 / 33, 7.0 / 15, -1, 0.04832786102235684, false)]
        [InlineData(4.084883935230265, 12, 5, 1.1183849408376891, 0.2190996037419418, 101271, 0.2, 23.0 / 18, 7.0 / 15, -1, 0.06430277631352785, false)]
        [InlineData(5.32992412435353, 10, 9, 1.1023180902015035, 0.23258029992346668, 100890, 0.3, 2.0 / 3, 7.0 / 27, -1, 0.021093260385989413, true)]
        public void AnOldCrossing_ThatGoesToOtherTriangles_IsNoReasonToRefuse(double degrees, int n, int k, double at, double hole, int seed, double length, double x, double y, int side, double size, bool single)
        {
            DMesh3 m = Wedge(degrees, n, k, at, hole, seed), body;
            int[] rim = Assert.Single(new MeshBoundaryLoops(m)).Vertices;
            var c = new Vector3d(x, y, side * Math.Tan(degrees * Math.PI / 360) * y);
            if (single) {
                Vector3d normal = m.GetTriNormal(m.TriangleIndices().OrderBy(t => m.GetTriCentroid(t).DistanceSquared(c)).First());
                Vector3d u = normal.UnitCross(Vector3d.AxisX), w = normal.Cross(u);
                Vector3d[] p = { c - size * normal + 0.3 * size * u, c - size * normal - 0.2 * size * u + 0.2 * size * w, c - size * normal - 0.2 * size * u - 0.2 * size * w, c + size * normal };
                body = new DMesh3();
                foreach (Index3i t in new[] { new Index3i(0, 2, 1), new Index3i(0, 1, 3), new Index3i(1, 2, 3), new Index3i(2, 0, 3) })
                    body.AppendTriangle(body.AppendVertex(p[t.a]), body.AppendVertex(p[t.b]), body.AppendVertex(p[t.c]));
            } else {
                body = new Sphere3Generator_NormalizedCube { Radius = 3 * size, EdgeVertices = 12 }.Generate().MakeDMesh();
                MeshTransforms.Translate(body, c);
            }
            new MeshEditor(m).AppendMesh(body);
            var f = new SmoothedHoleFill(m, EdgeLoop.FromVertices(m, rim)) { TargetEdgeLength = length };
            Assert.True(f.Apply());
            Assert.True(f.FillCrossedMesh);
        }

        // The same with a body in pieces that have no corner in common: a post of thin boxes that lie on each other, narrow and wide in turn. The fill moves the mesh from one
        // box to the next
        [Fact]
        public void AnOldCrossing_WithABodyInPieces_IsNoReasonToRefuse()
        {
            int named = 0;
            foreach (Vector2d at in new[] { new Vector2d(0.78, 0.53), new Vector2d(0.93, 0.53), new Vector2d(1.05, 0.65), new Vector2d(1.25, 0.58), new Vector2d(1.44, 0.56), new Vector2d(1.62, 0.62) }) {
                DMesh3 m = Wedge(0.9, 10, 9, 1.28, 0.38, 30);
                int[] rim = Assert.Single(new MeshBoundaryLoops(m)).Vertices;
                for (int k = -10; k < 10; ++k) {
                    double w = k % 2 == 0 ? 0.01 : 0.011;
                    var g = new TrivialBox3Generator { Box = new Box3d(new Vector3d(at.x, at.y, (2 * k + 1) * 0.002), new Vector3d(w, w, 0.002)), NoSharedVertices = false };
                    g.Generate();
                    new MeshEditor(m).AppendMesh(g.MakeDMesh());
                }
                DMesh3 before = new DMesh3(m);
                var f = new SmoothedHoleFill(m, EdgeLoop.FromVertices(m, rim)) { TargetEdgeLength = 0.3 };
                Assert.True(f.Apply());
                Assert.Equal(TheFillCrosses(before, m), f.FillCrossedMesh);
                if (f.FillCrossedMesh) named++;
            }
            Assert.True(named > 0);
        }

        // one side of the wedge goes through the other one beside the hole
        [Fact]
        public void WhereTheWedgeCrossedItselfBefore_TheFillIsKeptAndNamed()
        {
            DMesh3 m = Wedge(0.7, 8, 9, 1, 0.39, 70);
            int v = m.VertexIndices().OrderBy(i => m.GetVertex(i).DistanceSquared(new Vector3d(0.25, 2.0 / 9, 0.0014))).First();
            Vector3d p = m.GetVertex(v);
            m.SetVertex(v, new Vector3d(p.x, p.y, -3 * p.z));
            Assert.True(MeshRepairMetrics.HasSelfIntersections(m));
            SmoothedHoleFill f = Fill(m, 3.0 / 8, true);
            Assert.True(f.Apply());
            Assert.True(f.FillCrossedMesh);
        }

        // The body has a corner in common with the wedge beside the hole, so it is a part of the surface that crossed itself. Which part a crossing after the fill
        // belongs to is not sure then, and the fill is kept and named
        [Fact]
        public void WhereTheSurfaceCrossedItselfBefore_TheFillIsKeptAndNamed()
        {
            DMesh3 m = Wedge(0.7, 8, 9, 1, 0.39, 70), body = Body(0, 1, 0.55);
            int[] rim = Assert.Single(new MeshBoundaryLoops(m)).Vertices;
            Vector3d top = body.GetVertex(body.VertexIndices().First());
            int near = m.VertexIndices().OrderBy(v => m.GetVertex(v).DistanceSquared(top)).First();
            body.SetVertex(body.VertexIndices().First(), m.GetVertex(near));
            new MeshEditor(m).AppendMesh(body);
            var f = new SmoothedHoleFill(m, EdgeLoop.FromVertices(m, rim)) { TargetEdgeLength = 3.0 / 8 };
            Assert.True(f.Apply());
            Assert.True(f.FillCrossedMesh);
            Assert.True(m.CheckValidity(false, FailMode.ReturnOnly));
        }

        // The same where the crossing is not at the common corner: a strip of three triangles that begins at a corner of the wedge, goes on above it and through it at the end
        [Fact]
        public void WhereAPartFartherAwayCrossedTheSurfaceBefore_TheFillIsKeptAndNamed()
        {
            DMesh3 m = Wedge(0.7, 8, 9, 1, 0.39, 70);
            int[] rim = Assert.Single(new MeshBoundaryLoops(m)).Vertices;
            int first = m.VertexIndices().OrderBy(i => m.GetVertex(i).DistanceSquared(new Vector3d(0, 7.0 / 9, 0.0047))).First();
            double h = Math.Tan(0.7 * Math.PI / 360), y = 7.0 / 9;
            int Corner(double x, double back, double above) => m.AppendVertex(new Vector3d(x, y - back, h * (y - back) + above));
            int b = Corner(0.12, 0.12, 0.0002), c = Corner(0.13, 0.11, 0.0002), d = Corner(0.24, 0.24, 0.0002), below = Corner(0.25, 0.23, -0.0004);
            int touching = m.AppendTriangle(first, b, c), above = m.AppendTriangle(b, c, d), through = m.AppendTriangle(c, d, below);
            Assert.True(touching >= 0 && above >= 0);
            List<Index2i> crossings = MeshRepairMetrics.SelfIntersectionPairs(m);
            Assert.NotEmpty(crossings);
            Assert.All(crossings, p => Assert.Equal(through, Math.Max(p.a, p.b)));
            var f = new SmoothedHoleFill(m, EdgeLoop.FromVertices(m, rim)) { TargetEdgeLength = 3.0 / 8 };
            Assert.True(f.Apply());
            Assert.True(f.FillCrossedMesh);
        }
    }
}
