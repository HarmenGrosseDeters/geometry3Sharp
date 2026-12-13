using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2657: a hole fill that returns true must not intersect the mesh. MinimalHoleFill (a triangulation of the loop vertices
    /// only) cut through the surround of a hole on a bumpy tube in about half of the cases; it now checks its fill and declines,
    /// LiepaHoleFill's DP skips triangles that meet the mesh, and AutoHoleFill goes Minimal, Liepa, Smoothed.
    /// Scene: a torus whose tube radius is modulated (bump 0.7), a hole of the triangles within 2.0 of a seeded point on the tube.
    /// </summary>
    public class HoleFillSurroundIntersectionTests
    {
        static DMesh3 Torus(int N, int M, double bump)
        {
            var m = new DMesh3();
            var id = new int[N, M];
            for (int i = 0; i < N; ++i) for (int j = 0; j < M; ++j) {
                double a = 2 * Math.PI * i / N, b = 2 * Math.PI * j / M;
                double rr = 1 + bump * Math.Sin(5 * a + 3 * b);
                id[i, j] = m.AppendVertex(new Vector3d((3 + rr * Math.Cos(b)) * Math.Cos(a), (3 + rr * Math.Cos(b)) * Math.Sin(a), rr * Math.Sin(b)));
            }
            for (int i = 0; i < N; ++i) for (int j = 0; j < M; ++j) {
                int i1 = (i + 1) % N, j1 = (j + 1) % M;
                m.AppendTriangle(id[i, j], id[i1, j], id[i1, j1]); m.AppendTriangle(id[i, j], id[i1, j1], id[i, j1]);
            }
            return m;
        }

        // the punched torus of a seed, or null if the hole has more than one loop or too many vertices
        static DMesh3 Scene(int seed)
        {
            var rng = new Random(seed);
            DMesh3 m = Torus(60, 28, 0.7);
            double a = rng.NextDouble() * 6.28, b = rng.NextDouble() * 6.28;
            var c = new Vector3d((3 + Math.Cos(b)) * Math.Cos(a), (3 + Math.Cos(b)) * Math.Sin(a), Math.Sin(b));
            foreach (int t in m.TriangleIndices().ToList())
                if (m.GetTriCentroid(t).Distance(c) < 2.0) m.RemoveTriangle(t, true, false);
            var loops = new MeshBoundaryLoops(m);
            return loops.Count == 1 && loops.Loops[0].VertexCount <= 150 ? m : null;
        }

        static EdgeLoop Loop(DMesh3 m) => new MeshBoundaryLoops(m).Loops[0];

        sealed class Case { public int Seed; public DMesh3 Punched; public bool MinimalCuts; public bool LiepaPlainDeclines; }

        static readonly Lazy<List<Case>> cases = new Lazy<List<Case>>(() => {
            var list = new List<Case>();
            for (int s = 0; s < 24; ++s) {
                DMesh3 p = Scene(s);
                if (p == null) continue;
                var m1 = new DMesh3(p);
                var f1 = new MinimalHoleFill(m1, Loop(m1)) { CheckFill = false };
                bool cuts = f1.Apply() && SmoothedHoleFill.FillIntersectsMesh(m1, f1.FillTriangles);
                var m2 = new DMesh3(p);
                bool declines = !new LiepaHoleFill(m2, Loop(m2)) { AvoidMeshIntersections = false }.Apply();
                list.Add(new Case { Seed = s, Punched = p, MinimalCuts = cuts, LiepaPlainDeclines = declines });
            }
            return list;
        });

        static string Key(DMesh3 m) => string.Join(";", m.TriangleIndices().Select(t => m.GetTriangle(t)).Select(t => {
            if (t.a <= t.b && t.a <= t.c) return $"{t.a},{t.b},{t.c}";
            if (t.b <= t.a && t.b <= t.c) return $"{t.b},{t.c},{t.a}";
            return $"{t.c},{t.a},{t.b}";
        }).OrderBy(x => x, StringComparer.Ordinal));

        [Fact]
        public void Scene_HasCutsAndRescues()
        {
            // guards the fixture: the other tests mean nothing if the scene stops producing the cases
            Assert.True(cases.Value.Count(c => c.MinimalCuts) >= 4, "unchecked Minimal cuts through the surround");
            Assert.True(cases.Value.Count(c => c.LiepaPlainDeclines) >= 4, "unchecked-DP Liepa declines");
        }

        [Fact]
        public void Minimal_DeclinesAFillThatCutsTheSurround_MeshKept()
        {
            foreach (Case c in cases.Value.Where(c => c.MinimalCuts)) {
                var m = new DMesh3(c.Punched);
                EdgeLoop loop = Loop(m);
                var f = new MinimalHoleFill(m, loop);
                Assert.False(f.Apply(), "seed " + c.Seed);
                Assert.NotEqual("", f.FailureReason);
                Assert.Empty(f.FillTriangles);
                Assert.Equal(c.Punched.TriangleCount, m.TriangleCount);
                Assert.Equal(c.Punched.VertexCount, m.VertexCount);
                foreach (int e in loop.Edges) Assert.True(m.IsBoundaryEdge(e), "seed " + c.Seed);
                Assert.Equal(Key(c.Punched), Key(m));
            }
        }

        [Fact]
        public void Minimal_ATrueFillNeverIntersects_AndKeepsTheUncheckedFillOtherwise()
        {
            foreach (Case c in cases.Value) {
                var m = new DMesh3(c.Punched);
                var f = new MinimalHoleFill(m, Loop(m));
                if (f.Apply()) {
                    Assert.False(SmoothedHoleFill.FillIntersectsMesh(m, f.FillTriangles), "seed " + c.Seed);
                    Assert.False(c.MinimalCuts, "seed " + c.Seed);
                    var u = new DMesh3(c.Punched);
                    new MinimalHoleFill(u, Loop(u)) { CheckFill = false }.Apply();
                    Assert.Equal(Key(u), Key(m));   // (a clean fill is the one without the check)
                } else
                    Assert.True(c.MinimalCuts, "seed " + c.Seed);
            }
        }

        [Fact]
        public void Liepa_AvoidingTheMesh_FillsWhatTheCheckAloneRefused()
        {
            int rescued = 0;
            foreach (Case c in cases.Value) {
                var m = new DMesh3(c.Punched);
                var f = new LiepaHoleFill(m, Loop(m));
                if (!f.Apply()) { Assert.True(c.LiepaPlainDeclines, "seed " + c.Seed); continue; }
                Assert.False(SmoothedHoleFill.FillIntersectsMesh(m, f.FillTriangles), "seed " + c.Seed);
                Assert.True(m.IsClosed());
                Assert.Equal("", MeshRobustRepair.NotCleanReason(m, true));
                if (c.LiepaPlainDeclines) ++rescued;
                else {          // (the best triangulation did not meet the mesh: the same weight as without the option; a tie may pick another triangulation)
                    var u = new DMesh3(c.Punched);
                    var fu = new LiepaHoleFill(u, Loop(u)) { AvoidMeshIntersections = false };
                    Assert.True(fu.Apply());
                    Assert.True(Math.Abs(fu.MaxDihedralAngle - f.MaxDihedralAngle) <= LiepaHoleFill.AngleTolerance, "seed " + c.Seed);
                }
            }
            Assert.True(rescued >= 1, "at least one refused fill is found");
        }

        [Fact]
        public void Auto_TrueMeansClean_FalseKeepsTheMesh_AndFillsMoreThanMinimal()
        {
            int ok = 0, minimalOk = 0;
            foreach (Case c in cases.Value) {
                var m = new DMesh3(c.Punched);
                var f = new AutoHoleFill(m, Loop(m)) { TargetEdgeLength = 0.2 };
                if (f.Apply()) {
                    ++ok;
                    Assert.True(m.IsClosed(), "seed " + c.Seed);
                    Assert.Equal("", MeshRobustRepair.NotCleanReason(m, true));
                } else {
                    Assert.Equal(Key(c.Punched), Key(m));
                    Assert.False(m.IsClosed());
                }
                if (!c.MinimalCuts) ++minimalOk;
            }
            Assert.True(ok > minimalOk, $"Auto fills {ok}, a checked Minimal alone {minimalOk}");
        }

        // a tetrahedron without two faces, whose hole a-b-c-d has the diagonal ac as an existing edge; with d here the diagonal bd would fold, so the
        // fill takes ac, which the back propagation splits at its midpoint: two triangles of the mesh change and touch the fill (the fill list lacks them)
        static DMesh3 TetraWithSplitDiagonal()
        {
            var m = new DMesh3();
            foreach (Vector3d v in new[] { new Vector3d(0, 0, 0), new Vector3d(3, 0, 0), new Vector3d(1, 2, 0), new Vector3d(1.9293273221372287, -0.30362465619278334, 0.4613856330799804) })
                m.AppendVertex(v);
            m.AppendTriangle(0, 2, 1);
            m.AppendTriangle(0, 3, 2);
            return m;
        }

        [Fact]
        public void Minimal_AFillThatSplitsAnOutsideEdge_IsJudgedWithTheChangedTriangles()
        {
            DMesh3 u = TetraWithSplitDiagonal();
            var uf = new MinimalHoleFill(u, new MeshBoundaryLoops(u).Loops[0]) { CheckFill = false };
            Assert.True(uf.Apply());
            Assert.Equal(5, u.VertexCount);   // (the fixture: an edge outside was split)
            Assert.Equal("self-intersections", MeshRobustRepair.NotCleanReason(u, true));

            DMesh3 m = TetraWithSplitDiagonal();
            var f = new MinimalHoleFill(m, new MeshBoundaryLoops(m).Loops[0]);
            Assert.False(f.Apply());
            Assert.NotEqual("", f.FailureReason);
            Assert.False(m.IsClosed());
            Assert.Equal(0, MeshRepairMetrics.SelfIntersections(m));

            DMesh3 a = TetraWithSplitDiagonal();
            if (new AutoHoleFill(a, new MeshBoundaryLoops(a).Loops[0]) { TargetEdgeLength = 0.5 }.Apply())
                Assert.Equal("", MeshRobustRepair.NotCleanReason(a, true));
            else
                Assert.Equal(0, MeshRepairMetrics.SelfIntersections(a));
        }

        // two flat triangles of the plane z = 0, the second inside the first and sharing no vertex: boxes of zero thickness, which the open
        // AxisAlignedBox3d.Intersects never meets (the check missed such pairs on axis-aligned models, #2657)
        static DMesh3 FlatNested()
        {
            var m = new DMesh3();
            foreach (var p in new[] { new Vector3d(0, 0, 0), new Vector3d(4, 0, 0), new Vector3d(0, 4, 0), new Vector3d(1, 1, 0), new Vector3d(2, 1, 0), new Vector3d(1, 2, 0) })
                m.AppendVertex(p);
            m.AppendTriangle(0, 1, 2);
            m.AppendTriangle(3, 4, 5);
            return m;
        }

        [Fact]
        public void FlatTrianglesOfOnePlane_AreSeenAsIntersecting()
        {
            DMesh3 m = FlatNested();
            Assert.True(MeshRepairMetrics.HasSelfIntersections(m));
            Assert.True(SmoothedHoleFill.FillIntersectsMesh(m, new[] { 1 }));
            Assert.True(SmoothedHoleFill.FillIntersectsMesh(m, new[] { 0 }));
            Assert.False(SmoothedHoleFill.FillIsSound(m, new[] { 1 }));
            // the same pair apart: no intersection
            var apart = new DMesh3(m);
            for (int v = 3; v < 6; ++v) apart.SetVertex(v, apart.GetVertex(v) + new Vector3d(10, 0, 0));
            Assert.False(SmoothedHoleFill.FillIntersectsMesh(apart, new[] { 1 }));
            // triangles whose boxes only touch at a face: no intersection, none reported
            var touch = new DMesh3();
            foreach (var p in new[] { new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(0, 1, 1), new Vector3d(1, 0, 0.5), new Vector3d(2, 0, 0), new Vector3d(1, 1, 1) })
                touch.AppendVertex(p);
            touch.AppendTriangle(0, 1, 2);
            touch.AppendTriangle(3, 4, 5);
            Assert.Equal(MeshRepairMetrics.HasSelfIntersections(touch), SmoothedHoleFill.FillIntersectsMesh(touch, new[] { 1 }));
        }

        [Fact]
        public void LiepaCandidateTest_SeesAFlatTriangleInsideAFlatOne()
        {
            DMesh3 m = FlatNested();
            // the grid tests a candidate triangle (here on the vertices of triangle 1) against the other mesh triangles by their boxes
            var grid = LiepaHoleFill.OldTriangleGrid.TryBuild(m, new[] { 3, 4, 5 });
            Assert.True(grid.Intersects(3, 4, 5));
        }

        [Fact]
        public void Auto_ReuseOnAFreshCopyGivesTheSameFill()
        {
            Case c = cases.Value.First(x => x.MinimalCuts && x.LiepaPlainDeclines == false);
            string Run() {
                var m = new DMesh3(c.Punched);
                Assert.True(new AutoHoleFill(m, Loop(m)) { TargetEdgeLength = 0.2 }.Apply());
                return Key(m);
            }
            Assert.Equal(Run(), Run());
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void Invariance_LiepaAndAutoGiveTheSameFillInEveryFrame(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            // a case Minimal cuts and the avoiding DP fills
            Case c = cases.Value.First(x => x.MinimalCuts && x.LiepaPlainDeclines);
            DMesh3 m0 = new DMesh3(c.Punched), m1 = Invariance.Transformed(c.Punched, s);
            var l0 = new LiepaHoleFill(m0, Loop(m0)); var l1 = new LiepaHoleFill(m1, Loop(m1));
            bool o0 = l0.Apply(), o1 = l1.Apply();
            if (s.IsExact) {
                Assert.Equal(o0, o1);
                Assert.Equal(Key(m0), Key(m1));
            }
            if (o1) Assert.False(SmoothedHoleFill.FillIntersectsMesh(m1, l1.FillTriangles));
            DMesh3 a0 = new DMesh3(c.Punched), a1 = Invariance.Transformed(c.Punched, s);
            bool r0 = new AutoHoleFill(a0, Loop(a0)) { TargetEdgeLength = 0.2 }.Apply();
            bool r1 = new AutoHoleFill(a1, Loop(a1)) { TargetEdgeLength = 0.2 * s.Scale }.Apply();
            if (s.IsExact) { Assert.Equal(r0, r1); Assert.Equal(Key(a0), Key(a1)); }
            if (r1) Assert.False(SmoothedHoleFill.FillIntersectsMesh(a1, Enumerable.Range(0, a1.MaxTriangleID)));
        }
    }
}
