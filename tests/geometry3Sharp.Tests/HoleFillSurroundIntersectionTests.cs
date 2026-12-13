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
            Assert.Equal(5, rescued);       // (pinned: the scene gives 5 holes the plain DP loses to the check; a candidate test that skips some candidates finds fewer)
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
        // fill takes ac, which the back propagation splits at its midpoint: two triangles of the mesh change and touch the fill (the fill list lacks them).
        // The fill triangles alone also give the decline here (known survivor: judging only FillTriangles passes this test; no fixture is known where
        // only the changed halves intersect), so the test pins the split path (5 vertices), not the use of the changed triangles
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
            var af = new AutoHoleFill(a, new MeshBoundaryLoops(a).Loops[0]) { TargetEdgeLength = 0.5 };
            if (af.Apply())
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

        // the plane of the flat pair: axis 0 is x = 0, axis 1 is y = 0, axis 2 is z = 0 (a box test open on one axis only passes some of them)
        static DMesh3 FlatNestedIn(int axis)
        {
            DMesh3 m = FlatNested();
            foreach (int v in m.VertexIndices().ToList()) {
                Vector3d p = m.GetVertex(v);
                m.SetVertex(v, axis == 0 ? new Vector3d(p.z, p.x, p.y) : (axis == 1 ? new Vector3d(p.x, p.z, p.y) : p));
            }
            return m;
        }

        [Theory]
        [InlineData(0)]
        [InlineData(1)]
        [InlineData(2)]
        public void FlatPairInEveryCoordinatePlane_IsSeen(int axis)
        {
            DMesh3 m = FlatNestedIn(axis);
            Assert.True(MeshRepairMetrics.HasSelfIntersections(m));
            Assert.True(SmoothedHoleFill.FillIntersectsMesh(m, new[] { 1 }));
            var grid = LiepaHoleFill.OldTriangleGrid.TryBuild(m, new[] { 3, 4, 5 });
            Assert.True(grid.Intersects(3, 4, 5));
        }

        [Fact]
        public void FillWithANonFiniteVertex_IsNeverSound()
        {
            DMesh3 m = FlatNested();
            m.SetVertex(4, new Vector3d(double.NaN, 1, 0));
            Assert.True(SmoothedHoleFill.FillIntersectsMesh(m, new[] { 1 }));
        }

        [Fact]
        public void GridRegistersATriangleInEveryCellItCovers()
        {
            // a large flat triangle and 30 tiny ones far from each other give a grid of several cells per axis; the candidate lies in a cell that is
            // not the cell of the large triangle's lowest corner but inside the large triangle
            var m = new DMesh3();
            int a = m.AppendVertex(new Vector3d(0, 0, 0)), b = m.AppendVertex(new Vector3d(20, 0, 0)), c = m.AppendVertex(new Vector3d(0, 20, 0));
            m.AppendTriangle(a, b, c);
            for (int k = 0; k < 30; ++k) {
                double x = 1 + 0.5 * k, y = 18 - 0.5 * k, z = -0.9 + 0.06 * k;     // (inside the box of the loop: z in [-1, 1])
                int p = m.AppendVertex(new Vector3d(x, y, z)), q = m.AppendVertex(new Vector3d(x + 0.1, y, z)), r = m.AppendVertex(new Vector3d(x, y + 0.1, z));
                m.AppendTriangle(p, q, r);
            }
            int d = m.AppendVertex(new Vector3d(8, 8, -1)), e = m.AppendVertex(new Vector3d(9, 8, 1)), f = m.AppendVertex(new Vector3d(8, 9, 1));
            var grid = LiepaHoleFill.OldTriangleGrid.TryBuild(m, new[] { a, b, c, d, e, f });
            Assert.True(grid.Intersects(d, e, f));
            Assert.True(MeshRepairMetrics.HasSelfIntersections(Add(m, d, e, f)));
            // non-vacuous: the tiny triangles are in the grid (a candidate on one of them is found) and the candidate meets only the large triangle
            Assert.True(grid.Intersects(m.AppendVertex(new Vector3d(1.02, 18.03, -0.95)), m.AppendVertex(new Vector3d(1.02, 18.03, -0.85)), m.AppendVertex(new Vector3d(1.05, 18.03, -0.9))));
            Assert.False(MeshRepairMetrics.HasSelfIntersections(m));
        }

        static DMesh3 Add(DMesh3 m, int d, int e, int f) { var c = new DMesh3(m); c.AppendTriangle(d, e, f); return c; }

        // a flat plate (z = 0) of 6 x 6 cells without the triangle at the middle, and a separate triangle that pierces the hole
        static DMesh3 PlateWithTriangularHolePierced()
        {
            var m = new DMesh3();
            var id = new int[7, 7];
            for (int j = 0; j <= 6; ++j) for (int i = 0; i <= 6; ++i) id[i, j] = m.AppendVertex(new Vector3d(i, j, 0));
            for (int j = 0; j < 6; ++j) for (int i = 0; i < 6; ++i) {
                    int t0 = m.AppendTriangle(id[i, j], id[i + 1, j], id[i + 1, j + 1]);
                    int t1 = m.AppendTriangle(id[i, j], id[i + 1, j + 1], id[i, j + 1]);
                    if (i == 3 && j == 3) m.RemoveTriangle(t0, true, false);
                }
            // (a one-triangle hole: the removed triangle is (3,3), (4,3), (4,4), a loop of three vertices)
            int u = m.AppendVertex(new Vector3d(3.7, 3.4, -1)), v = m.AppendVertex(new Vector3d(3.7, 3.4, 1)), w = m.AppendVertex(new Vector3d(3.9, 3.6, 1));
            m.AppendTriangle(u, v, w);
            return m;
        }

        [Fact]
        public void ThreeVertexLoop_ThroughWhichATriangleRuns_IsNotFilledByAnyFiller()
        {
            DMesh3 p = PlateWithTriangularHolePierced();
            EdgeLoop Hole(DMesh3 m) => new MeshBoundaryLoops(m).Loops.First(l => l.VertexCount == 3 && l.Vertices.All(v => m.GetVertex(v).z == 0));
            Assert.Equal(3, Hole(p).VertexCount);
            var u = new DMesh3(p);
            var unchecked1 = new MinimalHoleFill(u, Hole(u)) { CheckFill = false };
            Assert.True(unchecked1.Apply());
            Assert.True(MeshRepairMetrics.HasSelfIntersections(u));     // (the fixture: the fill pierces)
            var a = new DMesh3(p); var minimal = new MinimalHoleFill(a, Hole(a));
            Assert.False(minimal.Apply());
            Assert.Equal(p.TriangleCount, a.TriangleCount);
            var b = new DMesh3(p); var liepa = new LiepaHoleFill(b, Hole(b));
            Assert.False(liepa.Apply());
            Assert.Equal(p.TriangleCount, b.TriangleCount);
            var c = new DMesh3(p); var auto = new AutoHoleFill(c, Hole(c)) { TargetEdgeLength = 0.5 };
            if (auto.Apply()) Assert.False(MeshRepairMetrics.HasSelfIntersections(c));
            else Assert.Equal(p.TriangleCount, c.TriangleCount);
        }

        [Fact]
        public void NonFiniteTriangleInTheMesh_DoesNotThrowInAnyFiller()
        {
            DMesh3 p = PlateWithTriangularHolePierced();
            int bad = p.AppendVertex(new Vector3d(double.NaN, 0, 0));
            p.AppendTriangle(bad, p.AppendVertex(new Vector3d(1, 1, 5)), p.AppendVertex(new Vector3d(2, 1, 5)));
            EdgeLoop Hole(DMesh3 m) => new MeshBoundaryLoops(m).Loops.First(l => l.VertexCount == 3 && l.Vertices.All(v => m.GetVertex(v).z == 0));
            var a = new DMesh3(p); new MinimalHoleFill(a, Hole(a)).Apply();
            var b = new DMesh3(p); new LiepaHoleFill(b, Hole(b)).Apply();
            var c = new DMesh3(p); new AutoHoleFill(c, Hole(c)) { TargetEdgeLength = 0.5 }.Apply();
        }

        [Fact]
        public void AvoidanceWorkCap_StopsTheAvoidanceDeterministically_AndTheCheckStillDecides()
        {
            foreach (Case c in cases.Value) {
                var plain = new DMesh3(c.Punched);
                bool okPlain = new LiepaHoleFill(plain, Loop(plain)) { AvoidMeshIntersections = false }.Apply();
                var capped = new DMesh3(c.Punched);
                var f = new LiepaHoleFill(capped, Loop(capped)) { MaxAvoidanceWork = 0 };
                bool ok = f.Apply();
                Assert.True(f.AvoidanceStopped, "seed " + c.Seed);          // (a cap of 0 stops it at the first candidate)
                Assert.Equal(okPlain, ok);                                   // (the DP then runs as without the avoidance)
                if (ok) { Assert.Equal(Key(plain), Key(capped)); Assert.False(SmoothedHoleFill.FillIntersectsMesh(capped, Enumerable.Range(0, capped.MaxTriangleID))); }
                var again = new DMesh3(c.Punched);
                var f2 = new LiepaHoleFill(again, Loop(again)) { MaxAvoidanceWork = 5000 };
                bool ok2 = f2.Apply();
                var again2 = new DMesh3(c.Punched);
                Assert.Equal(ok2, new LiepaHoleFill(again2, Loop(again2)) { MaxAvoidanceWork = 5000 }.Apply());
                if (ok2) Assert.Equal(Key(again), Key(again2));
            }
        }

        // a fine torus with a hole of the given radius (a loop of the size n): the avoidance work is counted (box tests, exact tests as 20), not timed
        static DMesh3 FineTorusHole(double radius)
        {
            DMesh3 m = Torus(240, 200, 0.5);
            var c = new Vector3d(4, 0, 0);
            foreach (int t in m.TriangleIndices().ToList())
                if (m.GetTriCentroid(t).Distance(c) < radius) m.RemoveTriangle(t, true, false);
            return m;
        }

        [Fact]
        public void AvoidanceWork_SizeSeries_IsDeterministic_GrowsWithTheLoop_AndTheCapBinds()
        {
            long[] work = new long[2]; int[] n = new int[2]; double[] radii = { 0.5, 0.7 };
            for (int k = 0; k < 2; ++k) {
                DMesh3 p = FineTorusHole(radii[k]);
                n[k] = Loop(p).VertexCount;
                var a = new DMesh3(p); var fa = new LiepaHoleFill(a, Loop(a));
                Assert.True(fa.Apply(), fa.FailureReason);
                Assert.False(fa.AvoidanceStopped);
                var b = new DMesh3(p); var fb = new LiepaHoleFill(b, Loop(b));
                Assert.True(fb.Apply());
                Assert.Equal(fa.AvoidanceWork, fb.AvoidanceWork);          // (counted, so the same on every machine and run)
                Assert.Equal(Key(a), Key(b));
                work[k] = fa.AvoidanceWork;
            }
            Assert.True(n[1] > n[0] && work[1] > work[0] && work[0] > 0);
            // the measured growth is about n^4.8 (the DP tests the candidates that become a cell's best against the surround that a candidate's box covers); a bound of n^6 catches a blow-up
            Assert.True((double)work[1] / work[0] <= Math.Pow((double)n[1] / n[0], 6), $"work {work[0]} at n={n[0]}, {work[1]} at n={n[1]}");
            // the cap binds: a cap below the work of the larger loop stops the avoidance, and the count ends within one query of the cap
            DMesh3 big = FineTorusHole(radii[1]);
            long cap = work[1] / 4;
            var c = new DMesh3(big); var fc = new LiepaHoleFill(c, Loop(c)) { MaxAvoidanceWork = cap };
            bool ok = fc.Apply();
            Assert.True(fc.AvoidanceStopped);
            Assert.InRange(fc.AvoidanceWork, cap, cap + 200000);
            if (ok) Assert.False(SmoothedHoleFill.FillIntersectsMesh(c, Enumerable.Range(0, c.MaxTriangleID)));
        }


        static DMesh3 Plate()
        {
                var p = new DMesh3();
                const int N = 21;
                var id = new int[N, N];
                for (int i = 0; i < N; ++i) for (int j = 0; j < N; ++j) id[i, j] = p.AppendVertex(new Vector3d(i, j, 0.05 * Math.Sin(i * 0.7) * Math.Cos(j * 0.9)));
                for (int i = 0; i + 1 < N; ++i) for (int j = 0; j + 1 < N; ++j) {
                    p.AppendTriangle(id[i, j], id[i + 1, j], id[i + 1, j + 1]); p.AppendTriangle(id[i, j], id[i + 1, j + 1], id[i, j + 1]);
                }
                foreach (int t in p.TriangleIndices().ToList())
                    if (p.GetTriCentroid(t).Distance(new Vector3d(10, 10, 0)) < 3.2) p.RemoveTriangle(t, true, false);
                return p;
            }

        // a surround that already intersects itself (two small triangles crossing each other and the plate at a corner of the hole box, touching nothing of the fill) does not make a
        // clean fill decline: only pairs with a fill triangle count (a check that counts all pairs of the nearby triangles refuses the hole)
        [Fact]
        public void SurroundThatAlreadyIntersectsItself_DoesNotStopACleanFill()
        {
            DMesh3 m = Plate();
            Vector3d c = new Vector3d(7.3, 7.3, 0);     // (inside the box of the hole, outside the fill: it crosses the plate and itself)
            int a = m.AppendVertex(c + new Vector3d(-0.3, 0, 0)), b = m.AppendVertex(c + new Vector3d(0.3, 0, 0)), d = m.AppendVertex(c + new Vector3d(0, 0.3, 0));
            int e = m.AppendVertex(c + new Vector3d(0, 0.1, -0.3)), f = m.AppendVertex(c + new Vector3d(0.1, 0.1, 0.3)), g = m.AppendVertex(c + new Vector3d(-0.1, 0.1, 0.3));
            m.AppendTriangle(a, b, d); m.AppendTriangle(e, f, g);
            Assert.True(MeshRepairMetrics.HasSelfIntersections(m), "setup: the surround intersects itself");
            var f1 = new MinimalHoleFill(m, new MeshBoundaryLoops(m).Loops.Where(l => l.VertexCount > 3).OrderBy(l => l.VertexCount).First());
            Assert.True(f1.Apply(), f1.FailureReason);
            Assert.False(SmoothedHoleFill.FillIntersectsMesh(m, f1.FillTriangles));
        }

        [Fact]
        public void LiepaAvoidanceCounters_AreResetByEveryApply()
        {
            Case c = cases.Value.First();
            var m = new DMesh3(c.Punched);
            var f = new LiepaHoleFill(m, Loop(m)) { MaxAvoidanceWork = 0 };
            f.Apply();
            Assert.True(f.AvoidanceStopped);
            Assert.True(f.AvoidanceWork > 0);
            f.FillLoop = null;      // (an early return: the counters of the earlier run must not stay)
            Assert.False(f.Apply());
            Assert.False(f.AvoidanceStopped);
            Assert.Equal(0, f.AvoidanceWork);
        }

        [Fact]
        public void Auto_WhenMinimalAndLiepaDecline_UsesTheSmoothedFill_AndNamesIt()
        {
            // the stages above are switched off by hand (stand-ins for a loop above Liepa's MaxLoopVertices and a declined minimal fill)
            var m = Plate();
            EdgeLoop hole = new MeshBoundaryLoops(m).Loops.OrderBy(l => l.VertexCount).First();
            var f = new AutoHoleFill(m, hole) { TargetEdgeLength = 0.7, SkipMinimal = true, LiepaMaxLoopVertices = 3 };
            Assert.True(f.Apply());
            Assert.Equal("smoothed", f.UsedFill);
            Assert.Equal(0, MeshRepairMetrics.SelfIntersections(m));
            var l2 = Plate();
            var g = new AutoHoleFill(l2, new MeshBoundaryLoops(l2).Loops.OrderBy(l => l.VertexCount).First()) { TargetEdgeLength = 0.7, SkipMinimal = true };
            Assert.True(g.Apply());
            Assert.Equal("liepa", g.UsedFill);
        }

        // ---- the scan of FillIntersectsMesh: chunks of 16384 ids, parallel above 4 chunks ----
        // the fill is triangle 0 (flat, z = 0); the other triangles are far away tiny ones, except the one at pierceId, which pierces triangle 0
        static DMesh3 BigScan(int count, int pierceId)
        {
            var m = new DMesh3();
            m.AppendTriangle(m.AppendVertex(new Vector3d(0, 0, 0)), m.AppendVertex(new Vector3d(1, 0, 0)), m.AppendVertex(new Vector3d(0, 1, 0)));
            for (int k = 1; k < count; ++k) {
                if (k == pierceId) {
                    m.AppendTriangle(m.AppendVertex(new Vector3d(0.2, 0.2, -1)), m.AppendVertex(new Vector3d(0.3, 0.2, 1)), m.AppendVertex(new Vector3d(0.2, 0.3, 1)));
                    continue;
                }
                double x = 1000 + k;
                m.AppendTriangle(m.AppendVertex(new Vector3d(x, 0, 0)), m.AppendVertex(new Vector3d(x + 0.5, 0, 0)), m.AppendVertex(new Vector3d(x, 0.5, 0)));
            }
            return m;
        }

        [Theory]
        [InlineData(1)] [InlineData(16383)] [InlineData(16384)] [InlineData(32767)] [InlineData(32768)] [InlineData(65535)] [InlineData(65536)] [InlineData(70000 - 1)]
        public void Scan_FindsAPiercingTriangleAtEveryIdIncludingChunkEnds(int pierceId)
        {
            const int Count = 70000;      // (more than 4 chunks of 16384 ids: the parallel path)
            DMesh3 m = BigScan(Count, pierceId);
            Assert.True(SmoothedHoleFill.FillIntersectsMesh(m, new[] { 0 }));
        }

        [Fact]
        public void Scan_WithoutAPiercingTriangle_FindsNone()
        {
            Assert.False(SmoothedHoleFill.FillIntersectsMesh(BigScan(70000, -1), new[] { 0 }));
        }

        [Theory]
        [InlineData(1)] [InlineData(16383)] [InlineData(16384)] [InlineData(65536)] [InlineData(70000 - 1)]
        public void Scan_ParallelEqualsSerial_InAnyOrder(int pierceId)
        {
            DMesh3 m = BigScan(70000, pierceId);
            bool parallel = SmoothedHoleFill.FillIntersectsMesh(m, new[] { 0 });
            foreach (int order in new[] { 0, -1, 7 }) {
                gParallel.SerialOnThisThread = true;
                gParallel.SerialOrderOnThisThread = order;
                try { Assert.Equal(parallel, SmoothedHoleFill.FillIntersectsMesh(m, new[] { 0 })); }
                finally { gParallel.SerialOnThisThread = false; gParallel.SerialOrderOnThisThread = 0; }
            }
            Assert.True(parallel);
        }

        // the cheap corner rejection of the scan: a triangle whose two corners lie beyond one face of the fill's box and whose third corner is inside
        // still meets the fill; every axis, both sides and each corner as the inside one (a rejection that leaves out a corner drops it)
        [Theory]
        [InlineData(0, 1, 0)] [InlineData(0, 1, 1)] [InlineData(0, 1, 2)] [InlineData(0, -1, 0)] [InlineData(0, -1, 1)] [InlineData(0, -1, 2)]
        [InlineData(1, 1, 0)] [InlineData(1, 1, 1)] [InlineData(1, 1, 2)] [InlineData(1, -1, 0)] [InlineData(1, -1, 1)] [InlineData(1, -1, 2)]
        [InlineData(2, 1, 0)] [InlineData(2, 1, 1)] [InlineData(2, 1, 2)] [InlineData(2, -1, 0)] [InlineData(2, -1, 1)] [InlineData(2, -1, 2)]
        public void Scan_CornerRejection_KeepsATriangleWhoseThirdCornerReachesIn(int axis, int sign, int insideCorner)
        {
            // base frame: the fill (0,0,0) (1,0,0) (0,1,0); the other triangle has two corners at x = -0.1 (beyond the box) and one at x = 0.2,
            // its edges crossing the plane z = 0 inside the fill
            Vector3d[] other = { new Vector3d(-0.1, 0.2, -1), new Vector3d(-0.1, 0.3, -1), new Vector3d(0.2, 0.2, 1) };
            Vector3d[] fill = { new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(0, 1, 0) };
            Vector3d Map(Vector3d v) {
                double[] c = { sign * v.x, v.y, v.z };      // (x on the axis, mirrored for sign -1)
                var r = new double[3];
                r[axis] = c[0]; r[(axis + 1) % 3] = c[1]; r[(axis + 2) % 3] = c[2];
                return new Vector3d(r[0], r[1], r[2]);
            }
            var m = new DMesh3();
            m.AppendTriangle(m.AppendVertex(Map(fill[0])), m.AppendVertex(Map(fill[1])), m.AppendVertex(Map(fill[2])));
            Vector3d[] o = Rotate(other, insideCorner);
            m.AppendTriangle(m.AppendVertex(Map(o[0])), m.AppendVertex(Map(o[1])), m.AppendVertex(Map(o[2])));
            Assert.True(MeshRepairMetrics.HasSelfIntersections(m), "setup: the triangles intersect");
            Assert.True(SmoothedHoleFill.FillIntersectsMesh(m, new[] { 0 }));
        }

        // the corner list rotated so that the corner with x = 0.2 stands at index k
        static Vector3d[] Rotate(Vector3d[] other, int k)
        {
            var r = new Vector3d[3];
            for (int i = 0; i < 3; ++i) r[(i + k + 1) % 3] = other[i];
            return r;
        }

        // the wrap step of MeshRobustRepair fills with the unchecked minimal fill (it resolves the cuts itself): on a hole whose minimal fill cuts,
        // RobustRepairWrapHoleFill.Fill gives that fill, not the fan that a declined checked fill would fall back to
        [Fact]
        public void RobustRepairWrap_UsesTheUncheckedMinimalFill()
        {
            Case c = cases.Value.First(x => x.MinimalCuts);
            DMesh3 m = new DMesh3(c.Punched);
            // a far closed tetrahedron: the hole is short against the diagonal of the mesh
            int a = m.AppendVertex(new Vector3d(500, 0, 0)), b = m.AppendVertex(new Vector3d(501, 0, 0)), d = m.AppendVertex(new Vector3d(500, 1, 0)), e = m.AppendVertex(new Vector3d(500, 0, 1));
            m.AppendTriangle(a, d, b); m.AppendTriangle(a, b, e); m.AppendTriangle(b, d, e); m.AppendTriangle(a, e, d);
            DMesh3 filled = RobustRepairWrapHoleFill.Fill(m, 1.0, 1e6, null, out int nFilled, out int nCand);
            Assert.NotNull(filled);
            Assert.Equal(1, nFilled);
            var expect = new DMesh3(m);
            Assert.True(new MinimalHoleFill(expect, Loop(expect)) { CheckFill = false }.Apply());
            Assert.Equal(Key(expect), Key(filled));
        }

        // Slow: runs Auto, Minimal and Liepa on every scene case (about 5 s).
        [Fact, Trait("Category", "Slow")]
        public void Auto_UsedFill_NamesTheFiller()
        {
            int minimal = 0, liepa = 0, smoothed = 0;
            foreach (Case c in cases.Value) {
                var m = new DMesh3(c.Punched);
                var f = new AutoHoleFill(m, Loop(m)) { TargetEdgeLength = 0.2 };
                bool ok = f.Apply();
                var mm = new DMesh3(c.Punched);
                bool minimalOk = new MinimalHoleFill(mm, Loop(mm)).Apply();
                if (!ok) { Assert.Equal("", f.UsedFill); continue; }
                bool liepaOk = false;
                if (!minimalOk) {
                    var ll = new DMesh3(c.Punched);
                    liepaOk = new LiepaHoleFill(ll, Loop(ll)).Apply();
                }
                if (minimalOk) { Assert.Equal("minimal", f.UsedFill); ++minimal; }
                else if (liepaOk) { Assert.Equal("liepa", f.UsedFill); ++liepa; }
                else { Assert.Equal("smoothed", f.UsedFill); ++smoothed; }
            }
            Assert.True(minimal > 0 && liepa > 0, $"minimal {minimal}, liepa {liepa}, smoothed {smoothed}");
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
