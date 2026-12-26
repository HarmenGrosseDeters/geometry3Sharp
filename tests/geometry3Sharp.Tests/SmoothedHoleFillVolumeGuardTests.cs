using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>#2749: the volume guard of SmoothedHoleFill (the unconstrained fill that lost volume is redone with ConstrainToHoleInterior).</summary>
    public class SmoothedHoleFillVolumeGuardTests
    {
        // a bumpy sphere (radius 1 +- amp) with a hole near a direction; the unconstrained fill of this hole (edge length 0.2) loses about 10 % of the cube of the hole's size
        static DMesh3 Bumpy(Vector3d near, double radius, double amp, int n, bool hole)
        {
            var g = new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = n }; g.Generate();
            DMesh3 m = g.MakeDMesh();
            foreach (int v in m.VertexIndices().ToList()) {
                Vector3d p = m.GetVertex(v);
                m.SetVertex(v, p * (1 + amp * Math.Sin(4 * p.x + 1) * Math.Cos(5 * p.y) * Math.Sin(3 * p.z)));
            }
            if (hole)
                foreach (int t in m.TriangleIndices().ToList())
                    if (m.GetTriCentroid(t).Distance(near) < radius) m.RemoveTriangle(t, true, false);
            return m;
        }

        static readonly Vector3d LossyAt = new Vector3d(Math.Cos(4.4), Math.Sin(4.4) * 0.6, Math.Sin(2.8)).Normalized;

        static DMesh3 Lossy(bool hole = true) => Bumpy(LossyAt, 0.25, 0.25, 14, hole);

        static double Volume(DMesh3 m)
        {
            Vector3d o = m.GetVertex(m.VertexIndices().First());
            double v = 0;
            foreach (int t in m.TriangleIndices()) {
                Index3i i = m.GetTriangle(t);
                v += (m.GetVertex(i.a) - o).Dot((m.GetVertex(i.b) - o).Cross(m.GetVertex(i.c) - o)) / 6.0;
            }
            return v;
        }

        static void AssertClosedManifold(DMesh3 m)
        {
            Assert.True(m.CheckValidity(true, FailMode.ReturnOnly));
            Assert.Empty(m.BoundaryEdgeIndices());
        }

        static SmoothedHoleFill Fill(DMesh3 m, Action<SmoothedHoleFill> set = null)
        {
            var loops = new MeshBoundaryLoops(m);
            Assert.Equal(1, loops.Count);
            var f = new SmoothedHoleFill(m, loops[0]) { KeepSurroundings = false, TargetEdgeLength = 0.2 };
            set?.Invoke(f);
            return f;
        }

        [Fact]
        public void Guard_RedoesALossyFillConstrained_AndKeepsTheVolume()
        {
            double v0 = Volume(Lossy(false));
            DMesh3 off = Lossy();
            var fo = Fill(off, f => f.VolumeGuard = 0);
            Assert.True(fo.Apply());
            AssertClosedManifold(off);
            double lossOff = Math.Abs(Volume(off) - v0);

            DMesh3 on = Lossy();
            var fg = Fill(on);
            Assert.True(fg.Apply());
            AssertClosedManifold(on);
            Assert.True(fg.VolumeGuardRetried);
            Assert.True(fg.VolumeChange < -0.03);
            double lossOn = Math.Abs(Volume(on) - v0);
            Assert.True(lossOff > 0.02, "the fixture must lose volume without the guard: " + lossOff);
            Assert.True(lossOn < 0.25 * lossOff, $"guard {lossOn} against {lossOff}");
            Assert.NotEmpty(fg.FillTriangles);
            foreach (int t in fg.FillTriangles) Assert.True(on.IsTriangle(t));
            foreach (int v in fg.FillVertices) Assert.True(on.IsVertex(v));
        }

        [Fact]
        public void Guard_Off_IsTheUnconstrainedFill()
        {
            DMesh3 a = Lossy(), b = Lossy();
            var fa = Fill(a, f => f.VolumeGuard = 0);
            var fb = Fill(b, f => f.VolumeGuard = 0);
            Assert.True(fa.Apply()); Assert.True(fb.Apply());
            Assert.False(fa.VolumeGuardRetried);
            Assert.Equal(0, fa.VolumeChange);
            Assert.Equal(a.TriangleCount, b.TriangleCount);
            Assert.Equal(Volume(a), Volume(b));
        }

        [Theory]
        [InlineData(false)] [InlineData(true)]
        public void Guard_ConstrainedDeclined_KeepsTheUnconstrainedFill(bool normals)
        {
            DMesh3 Lossy() { DMesh3 x = SmoothedHoleFillVolumeGuardTests.Lossy(); if (normals) MeshNormals.QuickCompute(x); else x.DiscardVertexNormals(); return x; }
            DMesh3 off = Lossy();
            Assert.True(Fill(off, f => f.VolumeGuard = 0).Apply());

            DMesh3 m = Lossy();
            var f2 = Fill(m, f => f.DeclineConstrainedForTests = true);
            Assert.True(f2.Apply());
            Assert.False(f2.VolumeGuardRetried);
            Assert.True(f2.VolumeChange < -0.03);
            AssertClosedManifold(m);
            // the fill is put back, not made again: the same mesh as without the guard, id for id
            Assert.Equal(off.TriangleIndices(), m.TriangleIndices());
            foreach (int t in off.TriangleIndices()) Assert.Equal(off.GetTriangle(t), m.GetTriangle(t));
            Assert.Equal(off.VertexIndices(), m.VertexIndices());
            foreach (int v in off.VertexIndices()) {
                Assert.Equal(off.GetVertex(v), m.GetVertex(v));
                if (off.HasVertexNormals) Assert.Equal(off.GetVertexNormal(v), m.GetVertexNormal(v));
            }
            Assert.True(f2.FillTriangles.Length > 0, $"ft={f2.FillTriangles.Length} tri={m.TriangleCount} att={f2.AttemptCount}");
            foreach (int t in f2.FillTriangles) Assert.True(m.IsTriangle(t));
        }

        // the replacement by the guard (hole in the bumpy sphere) and by the fallback (hole in a box): FillVertices are the inner vertices of its triangles, and it uses the caller's hook
        [Theory]
        [InlineData(false)] [InlineData(true)]
        public void Replacement_SetsFillVertices_AndUsesTheRemesherHook(bool fallback)
        {
            SmoothedHoleFill Make(out DMesh3 mesh, List<int> regions)
            {
                SmoothedHoleFill f;
                if (fallback) { mesh = PunchedBox(11, out EdgeLoop loop); f = new SmoothedHoleFill(mesh, loop) { KeepSurroundings = false, TargetEdgeLength = MeanEdge(loop) }; }
                else { mesh = Lossy(); f = Fill(mesh); }
                f.ConfigureRemesherF = (r, first) => regions.Add(((RegionRemesher)r).CurrentBaseTriangles.Length);
                return f;
            }
            var without = new List<int>(); var with = new List<int>();
            SmoothedHoleFill f0 = Make(out _, without); f0.VolumeGuard = 0; f0.FallBackToConstrained = false;
            Assert.Equal(!fallback, f0.Apply());
            SmoothedHoleFill f1 = Make(out DMesh3 m, with);
            Assert.True(f1.Apply());
            Assert.True(fallback ? f1.ConstrainedFallbackUsed : f1.VolumeGuardRetried);
            Assert.True(with.Count > without.Count && without.Count > 0, $"{with.Count} calls against {without.Count}");

            var tris = new HashSet<int>(f1.FillTriangles);
            int[] inner = f1.FillTriangles.SelectMany(t => { Index3i v = m.GetTriangle(t); return new[] { v.a, v.b, v.c }; }).Distinct().Where(v => m.VtxTrianglesItr(v).All(tris.Contains)).OrderBy(v => v).ToArray();
            Assert.NotEmpty(inner);
            Assert.Equal(inner, f1.FillVertices.OrderBy(v => v));
        }

        [Fact]
        public void Fallback_NotUsedAfterAnIncompleteUndo()
        {
            // as Guard_FillReachedBeyondTheRecord_IsKept, where the unconstrained fill fails: what is left is not the input, so nothing is built on it
            DMesh3 m = TorusWithHole(out EdgeLoop loop);
            var f = new SmoothedHoleFill(m, loop) { KeepSurroundings = false, TargetEdgeLength = MeanEdge(loop) };
            f.ConfigureRemesherF = (r, first) => { if (!first) PokeAround(m, ((RegionRemesher)r).CurrentBaseTriangles); };
            Assert.False(f.Apply());
            Assert.True(f.RestoreIncomplete);
            Assert.False(f.ConstrainedFallbackUsed);
        }

        // split all triangles that touch the region from outside, returns the number of new triangle ids
        // (all of them: the first new triangles can take ids that the fill freed, and those are recorded and can be undone)
        internal static int PokeAround(DMesh3 m, int[] tris)
        {
            var region = new HashSet<int>(tris);
            var outside = tris.SelectMany(t => { Index3i tv = m.GetTriangle(t); return new[] { tv.a, tv.b, tv.c }; }).Distinct()
                .SelectMany(v => m.VtxTrianglesItr(v)).Where(t => !region.Contains(t)).Distinct().OrderBy(t => t).ToList();
            int max = m.MaxTriangleID;
            foreach (int nt in outside) Assert.Equal(MeshResult.Ok, m.PokeTriangle(nt, out _));
            return m.MaxTriangleID - max;
        }

        [Fact]
        public void Guard_FillReachedBeyondTheRecord_IsKept()
        {
            // a ConfigureRemesherF that splits triangles outside the region it is given: the fill cannot be undone completely, so the guard must not try
            // (a partial undo leaves a mesh that is neither the input nor a fill)
            DMesh3 m = Lossy();
            int newIds = 0;
            var f2 = Fill(m, f => f.ConfigureRemesherF = (r, first) => {
                if (first) return;
                newIds += PokeAround(m, ((RegionRemesher)r).CurrentBaseTriangles);
            });
            Assert.True(f2.Apply());
            Assert.True(newIds > 0);
            Assert.True(f2.VolumeChange < -0.03, "the guard must have a reason to retry: " + f2.VolumeChange);
            Assert.False(f2.VolumeGuardRetried);
            Assert.False(f2.RestoreIncomplete);
            AssertClosedManifold(m);
            foreach (int t in f2.FillTriangles) Assert.True(m.IsTriangle(t));
        }

        [Fact]
        public void Guard_BelowThreshold_DoesNotRetry()
        {
            // a hole in a flat grid: nothing to lose
            var m = new DMesh3();
            const int n = 14;
            int[,] id = new int[n, n];
            for (int j = 0; j < n; ++j) for (int i = 0; i < n; ++i) id[i, j] = m.AppendVertex(new Vector3d(i, j, 0.02 * Math.Sin(0.7 * i) * Math.Cos(0.5 * j)));
            for (int j = 0; j + 1 < n; ++j) for (int i = 0; i + 1 < n; ++i) {
                m.AppendTriangle(id[i, j], id[i + 1, j + 1], id[i + 1, j]);
                m.AppendTriangle(id[i, j], id[i, j + 1], id[i + 1, j + 1]);
            }
            foreach (int t in m.TriangleIndices().ToList())
                if (m.GetTriCentroid(t).Distance(new Vector3d(6.5, 6.5, 0)) < 2.5) m.RemoveTriangle(t, true, false);
            var loops = new MeshBoundaryLoops(m);
            var f = new SmoothedHoleFill(m, loops.OrderBy(l => l.VertexCount).First()) { KeepSurroundings = false, TargetEdgeLength = 1 };
            Assert.True(f.Apply());
            Assert.False(f.VolumeGuardRetried);
            Assert.True(f.VolumeChange > -0.03, "change " + f.VolumeChange);
            Assert.Single(new MeshBoundaryLoops(m).ToList());
        }

        [Fact]
        public void Guard_ThresholdIsTheLimit()
        {
            DMesh3 probe = Lossy();
            var p = Fill(probe);
            Assert.True(p.Apply());
            double change = p.VolumeChange;       // < -0.03 (lossy fixture)
            DMesh3 below = Lossy();
            var fb = Fill(below, f => f.VolumeGuard = -change + 0.01);   // the loss is under this limit
            Assert.True(fb.Apply());
            Assert.False(fb.VolumeGuardRetried);
            Assert.Equal(change, fb.VolumeChange);
            DMesh3 above = Lossy();
            var fa = Fill(above, f => f.VolumeGuard = -change - 0.01);
            Assert.True(fa.Apply());
            Assert.True(fa.VolumeGuardRetried);
        }

        [Fact]
        public void Guard_NotInConstrainedMode_NorWithOffset()
        {
            DMesh3 c = Lossy();
            var fc = Fill(c, f => f.ConstrainToHoleInterior = true);
            fc.Apply();
            Assert.False(fc.VolumeGuardRetried);
            Assert.Equal(0, fc.VolumeChange);

            DMesh3 o = Lossy();
            var fo = Fill(o, f => f.OffsetDistance = 0.02);
            fo.Apply();
            Assert.False(fo.VolumeGuardRetried);
            Assert.Equal(0, fo.VolumeChange);
        }

        [Fact]
        public void Guard_ThreeVertexLoop_IsLeftAlone()
        {
            var m = new DMesh3();
            int a = m.AppendVertex(new Vector3d(0, 0, 0)), b = m.AppendVertex(new Vector3d(1, 0, 0)), c = m.AppendVertex(new Vector3d(0, 1, 0)), d = m.AppendVertex(new Vector3d(1, 1, 1));
            m.AppendTriangle(a, c, d); m.AppendTriangle(c, b, d); m.AppendTriangle(b, a, d);
            var f = Fill(m);
            Assert.True(f.Apply());
            Assert.False(f.VolumeGuardRetried);
            AssertClosedManifold(m);
        }

        [Fact]
        public void Guard_Reuse_GivesTheSameResult()
        {
            DMesh3 a = Lossy(), b = Lossy();
            var fa = Fill(a); Assert.True(fa.Apply());
            var fb = Fill(b); Assert.True(fb.Apply());
            Assert.Equal(fa.VolumeGuardRetried, fb.VolumeGuardRetried);
            Assert.Equal(fa.VolumeChange, fb.VolumeChange);
            Assert.Equal(Volume(a), Volume(b));
        }

        // #3208: torus (major 0.4, minor 0.17, 40 x 20 quads, rational circles, second diagonal), the triangles with centroid within `radius` of the vertex (0.57, 0, 0) removed: an 8-vertex hole the unconstrained fill declines
        static DMesh3 TorusWithHole(out EdgeLoop loop, double radius = 0.055, int variant = 3, int ci = 0, int cj = 0, bool check = true)
        {
            const int nu = 40, nv = 20;
            var m = new DMesh3();
            int[,] id = new int[nu, nv];
            for (int i = 0; i < nu; ++i) for (int j = 0; j < nv; ++j) {
                Vector2d cu = Circle(i, nu, (variant & 2) != 0), cv = Circle(j, nv, (variant & 2) != 0);
                id[i, j] = m.AppendVertex(new Vector3d((0.4 + 0.17 * cv.x) * cu.x, (0.4 + 0.17 * cv.x) * cu.y, 0.17 * cv.y));
            }
            for (int i = 0; i < nu; ++i) for (int j = 0; j < nv; ++j) {
                int i1 = (i + 1) % nu, j1 = (j + 1) % nv;
                if ((variant & 1) == 0) { m.AppendTriangle(id[i, j], id[i1, j], id[i1, j1]); m.AppendTriangle(id[i, j], id[i1, j1], id[i, j1]); }
                else { m.AppendTriangle(id[i, j], id[i1, j], id[i, j1]); m.AppendTriangle(id[i1, j], id[i1, j1], id[i, j1]); }
            }
            Vector3d c = m.GetVertex(id[ci, cj]);
            foreach (int t in m.TriangleIndices().ToList())
                if (m.GetTriCentroid(t).Distance(c) < radius) m.RemoveTriangle(t, true, false);
            var loops = new MeshBoundaryLoops(m);
            if (!check) { loop = null; return m; }
            Assert.True(loops.Count == 1, $"loops {loops.Count} v={string.Join(",", loops.Select(l => l.VertexCount))}");
            loop = loops[0];
            return m;
        }

        // a point of the unit circle: the angle, or the rational parametrization of each quadrant (t = k / steps in [0, 1])
        static Vector2d Circle(int k, int n, bool rational)
        {
            if (!rational) { double a = 2 * Math.PI * k / n; return new Vector2d(Math.Cos(a), Math.Sin(a)); }
            int per = n / 4, q = k / per; double t = (double)(k % per) / per;
            double x = (1 - t * t) / (1 + t * t), y = 2 * t / (1 + t * t);
            for (int r = 0; r < q; ++r) { double nx = -y, ny = x; x = nx; y = ny; }
            return new Vector2d(x, y);
        }

        internal static double MeanEdge(EdgeLoop l) { double s = 0; foreach (int e in l.Edges) { Index2i ev = l.Mesh.GetEdgeV(e); s += l.Mesh.GetVertex(ev.a).Distance(l.Mesh.GetVertex(ev.b)); } return s / l.Edges.Length; }

        [Fact]
        public void Fallback_TorusHoleTheUnconstrainedFillDeclines_IsFilledConstrained()
        {
            DMesh3 m0 = TorusWithHole(out EdgeLoop l0);
            var old = new SmoothedHoleFill(m0, l0) { KeepSurroundings = false, TargetEdgeLength = MeanEdge(l0), FallBackToConstrained = false };
            Assert.False(old.Apply());                        // the reproducer of #3208
            Assert.False(old.ConstrainedFallbackUsed);
            Assert.Equal(8, new MeshBoundaryLoops(m0).Loops[0].VertexCount);

            DMesh3 m = TorusWithHole(out EdgeLoop l);
            int[] loopVertices = l.Vertices.ToArray();
            var f = new SmoothedHoleFill(m, l) { KeepSurroundings = false, TargetEdgeLength = MeanEdge(l) };
            Assert.True(f.Apply());
            Assert.True(f.ConstrainedFallbackUsed);
            AssertClosedManifold(m);
            Assert.NotEmpty(f.FillTriangles);
            foreach (int t in f.FillTriangles) Assert.True(m.IsTriangle(t));
            // the list is the constrained fill's: it touches every vertex of the old loop and has the triangles of the new fill only
            var touched = new HashSet<int>();
            foreach (int t in f.FillTriangles) { Index3i i = m.GetTriangle(t); touched.Add(i.a); touched.Add(i.b); touched.Add(i.c); }
            foreach (int v in loopVertices) Assert.Contains(v, touched);
            Assert.True(f.FillTriangles.Length < m.TriangleCount / 4);
        }

        [Fact]
        public void Fallback_NotUsedWhereTheOffsetFillIsSound()
        {
            DMesh3 m = TorusWithHole(out EdgeLoop l);
            var f = new SmoothedHoleFill(m, l) { KeepSurroundings = false, TargetEdgeLength = MeanEdge(l), OffsetDistance = 0.01, OffsetDirection = Vector3d.AxisZ };
            Assert.True(f.Apply());
            Assert.False(f.ConstrainedFallbackUsed);
        }

        [Fact]
        public void Fallback_Off_KeepsTheFailureAndTheMesh()
        {
            DMesh3 m = TorusWithHole(out EdgeLoop l);
            var before = new DMesh3(m);
            var f = new SmoothedHoleFill(m, l) { KeepSurroundings = false, TargetEdgeLength = MeanEdge(l), FallBackToConstrained = false };
            Assert.False(f.Apply());
            Assert.Equal(before.TriangleCount, m.TriangleCount);
            Assert.Equal(before.VertexCount, m.VertexCount);
            foreach (int v in before.VertexIndices()) Assert.True(m.IsVertex(v) && m.GetVertex(v) == before.GetVertex(v));
            foreach (int t in before.TriangleIndices()) Assert.True(m.IsTriangle(t) && m.GetTriangle(t) == before.GetTriangle(t));
            Assert.Equal(8, new MeshBoundaryLoops(m).Loops[0].VertexCount);
        }

        [Fact]
        public void Fallback_NotUsedWhenTheUnconstrainedFillSucceeds()
        {
            DMesh3 m = Lossy();
            var f = Fill(m, x => x.VolumeGuard = 0);
            Assert.True(f.Apply());
            Assert.False(f.ConstrainedFallbackUsed);
        }

        [Fact]
        public void Reuse_TheOutputsAreThoseOfTheLastApply()
        {
            DMesh3 torus = TorusWithHole(out EdgeLoop l), lossy = Lossy(), again = TorusWithHole(out EdgeLoop l2), fresh = TorusWithHole(out EdgeLoop l3);
            var f = new SmoothedHoleFill(torus, l) { KeepSurroundings = false, TargetEdgeLength = MeanEdge(l) };
            Assert.True(f.Apply());
            Assert.True(f.ConstrainedFallbackUsed); Assert.False(f.VolumeGuardRetried); Assert.Equal(0, f.VolumeChange);
            f.Mesh = lossy; f.FillLoop = new MeshBoundaryLoops(lossy)[0]; f.TargetEdgeLength = 0.2;
            Assert.True(f.Apply());
            Assert.False(f.ConstrainedFallbackUsed); Assert.True(f.VolumeGuardRetried); Assert.True(f.VolumeChange < -0.03);
            f.Mesh = again; f.FillLoop = l2; f.TargetEdgeLength = MeanEdge(l2);
            Assert.True(f.Apply());
            Assert.True(f.ConstrainedFallbackUsed); Assert.False(f.VolumeGuardRetried); Assert.Equal(0, f.VolumeChange);
            Assert.True(new SmoothedHoleFill(fresh, l3) { KeepSurroundings = false, TargetEdgeLength = MeanEdge(l3) }.Apply());
            Assert.Equal(fresh.TriangleCount, again.TriangleCount);
            Assert.Equal(Volume(fresh), Volume(again));
        }

        // a gridded box with a hole over its edges: the constrained fill of these two leaves a triangle of area 0 on a straight stretch of the loop
        internal static DMesh3 PunchedBox(int seed, out EdgeLoop loop)
        {
            var q = new Random(seed); q.Next(3);
            var g = new GridBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(1, 0.7, 0.4)), EdgeVertices = 4 + q.Next(6) }; g.Generate();
            DMesh3 m = g.MakeDMesh();
            Assert.True(new MergeCoincidentEdges(m).Apply() && m.IsClosed());
            int[] all = m.TriangleIndices().ToArray();
            int first = all[q.Next(all.Length)], want = 4 + q.Next(30);
            var set = new HashSet<int> { first }; var queue = new Queue<int>(); queue.Enqueue(first);
            while (queue.Count > 0 && set.Count < want) {
                Index3i nb = m.GetTriNeighbourTris(queue.Dequeue());
                for (int j = 0; j < 3; ++j) if (nb[j] >= 0 && set.Count < want && set.Add(nb[j])) queue.Enqueue(nb[j]);
            }
            foreach (int t in set) m.RemoveTriangle(t, true, false);
            loop = new MeshBoundaryLoops(m).Loops.Single();
            return m;
        }

        // the guard and the fallback do not replace a clean result by one with a sliver (a real hole of the held-out run, #2749): such an attempt is retried or declined
        [Theory]
        [InlineData(1786843028)]
        [InlineData(2145370764)]
        public void ConstrainedReplacement_HasNoSliver_OrIsDeclined(int seed)
        {
            DMesh3 plain = PunchedBox(seed, out EdgeLoop l0);
            var c0 = new SmoothedHoleFill(plain, l0) { TargetEdgeLength = MeanEdge(l0), ConstrainToHoleInterior = true, mendSlivers = false };
            Assert.True(c0.Apply());
            Assert.True(SmoothedHoleFill.HasSliver(plain, c0.FillTriangles), "the fixture must show the sliver");

            DMesh3 m = PunchedBox(seed, out EdgeLoop l);
            var before = new DMesh3(m);
            var c = new SmoothedHoleFill(m, l) { TargetEdgeLength = MeanEdge(l), ConstrainToHoleInterior = true, declineSlivers = true, mendSlivers = false };
            if (c.Apply()) {
                AssertClosedManifold(m);
                Assert.False(SmoothedHoleFill.HasSliver(m, c.FillTriangles));
            } else {
                Assert.Equal(before.TriangleCount, m.TriangleCount);
                Assert.Equal(before.VertexCount, m.VertexCount);
            }
            Assert.True(c.AttemptCount > 1);
            Assert.True(new SmoothedHoleFill(m, l).constrained_copy(l).declineSlivers, "the guard and the fallback use this mode");

            // and through the public options
            DMesh3 p = PunchedBox(seed, out EdgeLoop lp);
            var f = new SmoothedHoleFill(p, lp) { KeepSurroundings = false, TargetEdgeLength = MeanEdge(lp) };
            if (f.Apply() && (f.VolumeGuardRetried || f.ConstrainedFallbackUsed)) Assert.False(SmoothedHoleFill.HasSliver(p, f.FillTriangles));
        }

        [Theory]
        [InlineData(1.0)]
        [InlineData(9.3326361850321888E-302)]       // 2^-1000
        [InlineData(1.0715086071862673E+301)]       // 2^1000
        public void HasSliver_IsTheRatioOfAltitudeAndLongestEdge(double s)
        {
            bool Sliver(double h)
            {
                var m = new DMesh3();
                m.AppendTriangle(m.AppendVertex(Vector3d.Zero), m.AppendVertex(new Vector3d(4 * s, 0, 0)), m.AppendVertex(new Vector3d(s, h * s, 0)));
                return SmoothedHoleFill.HasSliver(m, new[] { 0 });
            }
            Assert.False(Sliver(4.1e-6)); Assert.True(Sliver(3.9e-6)); Assert.True(Sliver(0)); Assert.False(Sliver(100));
        }

        public static IEnumerable<object[]> Frames() => Similarity.All().Select(s => new object[] { s.Name });

        [Theory]
        [MemberData(nameof(Frames))]
        public void Guard_IsInvariantUnderSimilarities(string name)
        {
            Similarity s = Similarity.All().First(x => x.Name == name);
            DMesh3 id = Lossy();
            var fi = Fill(id); Assert.True(fi.Apply());

            DMesh3 m = Lossy();
            foreach (int v in m.VertexIndices().ToList()) m.SetVertex(v, s.Apply(m.GetVertex(v)));
            var f = Fill(m, x => x.TargetEdgeLength = s.ApplyLength(fi.TargetEdgeLength));
            Assert.True(f.Apply());
            Assert.Equal(fi.VolumeGuardRetried, f.VolumeGuardRetried);
            AssertClosedManifold(m);
            if (s.Name.StartsWith("scale 2^") || s.Name == "identity")
                Assert.Equal(fi.VolumeChange, f.VolumeChange);
            else {      // the remeshing is not invariant under rotations: the loss differs, the decision is the same
                Assert.True(f.VolumeChange < -0.03, $"{fi.VolumeChange} {f.VolumeChange}");
                Assert.True(f.VolumeGuardRetried);
            }
        }
    }
}
