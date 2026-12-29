using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Issue 4622: where Reducer puts its vertices. Sheets with two sides (leaves, cloth: every triangle front and back, welded at the rim) lost their shape, or got
    /// vertices far outside the model, because nothing held the rim; and what is left far from the input says so (TargetReached, LargestErrorEstimate).
    /// </summary>
    public class ReducerFarVertexTests
    {
        // bent sheets with two sides, welded along three sides and open at the fourth
        internal static DMesh3 Leaves(int n, int nu, int nv, double bend, int seed = 3, bool otherDiagonals = false)
        {
            var rnd = new Random(seed);
            var m = new DMesh3(false);
            for (int k = 0; k < n; ++k) {
                Vector3d at = 10 * new Vector3d(rnd.NextDouble(), rnd.NextDouble(), rnd.NextDouble());
                double turn = 6 * rnd.NextDouble(), size = 0.6 + 0.8 * rnd.NextDouble();
                int[,] front = new int[nu + 1, nv + 1], back = new int[nu + 1, nv + 1];
                for (int i = 0; i <= nu; ++i)
                    for (int j = 0; j <= nv; ++j) {
                        double u = 2.0 * i / nu, v = ((double)j / nv - 0.5) * 0.7 * (1 - 0.25 * u), z = bend * (0.4 * u * u + 1.5 * v * v) + 0.004 * (rnd.NextDouble() - 0.5);
                        Vector3d p = at + size * new Vector3d(u * Math.Cos(turn) - v * Math.Sin(turn), u * Math.Sin(turn) + v * Math.Cos(turn), z);
                        front[i, j] = m.AppendVertex(p);
                        back[i, j] = j == 0 || j == nv || i == nu ? front[i, j] : m.AppendVertex(p);
                    }
                for (int i = 0; i < nu; ++i)
                    for (int j = 0; j < nv; ++j)
                        foreach (int[,] g in new[] { front, back }) {
                            int a = g[i, j], b = g[i + 1, j], c = g[i + 1, j + 1], d = g[i, j + 1];
                            bool corner = (i == 0 || i == nu - 1) && (j == 0 || j == nv - 1);
                            bool first = (i < nu / 2.0) == (j < nv / 2.0) != (otherDiagonals && g == back && !corner);      // (no triangle with three vertices on the rim)
                            foreach (Index3i t in first ? new[] { new Index3i(a, b, c), new Index3i(a, c, d) } : new[] { new Index3i(a, b, d), new Index3i(b, c, d) })
                                Assert.True((g == front ? m.AppendTriangle(t.a, t.b, t.c) : m.AppendTriangle(t.a, t.c, t.b)) >= 0);
                        }
            }
            return m;
        }

        // (the check for crossings would refuse sheets whose sides lie on each other)
        static Reducer Reduce(DMesh3 m, double share, Action<Reducer> set = null)
        {
            var r = new Reducer(m) { CheckSelfIntersections = false };
            set?.Invoke(r);
            r.ReduceToTriangleCount((int)(share * m.TriangleCount));
            return r;
        }

        static void Old(Reducer r) { r.RimDot = -1; r.LimitOptimalPoint = false; }

        // the largest distance between the two surfaces as a share of the first one's size
        static double Largest(DMesh3 a, DMesh3 b)
        {
            double size = a.GetBounds().DiagonalLength;
            var h = new MeshHausdorffDistance(a, b) { Tolerance = 2e-4 * size };
            h.Compute();
            return h.LowerBound / size;
        }

        [Theory]
        [InlineData(0.05, 0.5, 0.0005)]
        [InlineData(0.3, 0.5, 0.0015)]
        [InlineData(1.0, 0.3, 0.004)]
        public void SheetWithTwoSides_KeepsItsRim(double bend, double share, double limit)
        {
            DMesh3 m = Leaves(20, 12, 6, bend), now = new DMesh3(m), old = new DMesh3(m), free = new DMesh3(m);
            Reducer r = Reduce(now, share);
            Reduce(old, share, Old);
            Reduce(free, share, x => x.PreserveBoundaryShape = false);
            double d = Largest(m, now), before = Largest(m, old);
            Assert.True(r.TargetReached && now.TriangleCount <= share * m.TriangleCount && now.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(d < limit, $"{d}");
            Assert.True(before > 8 * d, $"{before} before, {d} now");
            // (without PreserveBoundaryShape too: the rim is no boundary)
            Assert.True(Rim(free) > 0.9 * Rim(m), $"{Rim(free)} of {Rim(m)}");
        }

        // the sides of the sheet are cut into triangles differently: the triangles at the rim are no copies of each other, their vertices are
        [Fact]
        public void SidesWithOtherDiagonals_KeepTheirRimToo()
        {
            DMesh3 m = Leaves(20, 12, 6, 0.3, 3, true), now = new DMesh3(m), old = new DMesh3(m);
            Reduce(now, 0.5);
            Reduce(old, 0.5, Old);
            double d = Largest(m, now), before = Largest(m, old);
            Assert.True(d < 0.0025 && before > 5 * d, $"{before} before, {d} now");
        }

        // a closed ball where single vertices were pushed over a neighbour, as in scans and noisy meshes: triangles lie back to back there too, but nothing has two
        // sides. Held like rims, the folds stayed and crossed the surface around them, and the ball lost up to a quarter of its volume
        [Theory]
        [InlineData(300, 0.3, 0.1)]
        [InlineData(100, 1.3, 0.03)]
        [InlineData(30, 1.3, 0.03)]
        public void FoldsInAClosedMesh_AreReducedAsBefore(int every, double push, double share)
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube { EdgeVertices = 40 }.Generate().MakeDMesh();
            new MergeCoincidentEdges(m).Apply();
            m = new DMesh3(m, true);
            var rnd = new Random(1);
            foreach (int v in m.VertexIndices().ToArray()) {
                if (rnd.Next(every) != 0)
                    continue;
                Vector3d w = m.GetVertex(m.VtxVerticesItr(v).First());
                m.SetVertex(v, w + push * (w - m.GetVertex(v)));
            }
            Assert.True(m.IsClosed() && Rim(m) > 0);
            DMesh3 now = new DMesh3(m), old = new DMesh3(m);
            Reducer r = Reduce(now, share, x => x.CheckSelfIntersections = true), before = Reduce(old, share, x => { x.CheckSelfIntersections = true; Old(x); });
            Assert.Equal(before.CheckStatus, r.CheckStatus);
            Assert.Equal("", Invariance.Difference(old, now));
        }

        // a thin solid with a sharp edge all round is no sheet: its edge may move with its faces
        [Fact]
        public void ThinEdgeOfASolid_IsNoRim()
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube { EdgeVertices = 25 }.Generate().MakeDMesh(), now, old;
            new MergeCoincidentEdges(m).Apply();
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v);
                double t = 1 - p.x * p.x - p.y * p.y;
                m.SetVertex(v, new Vector3d(p.x, p.y, p.z < 0 ? -0.01 * t : 0.01 * t));
            }
            Assert.True(Rim(m) > 1);
            Reduce(now = new DMesh3(m), 0.1);
            Reduce(old = new DMesh3(m), 0.1, x => x.RimDot = -1);
            Assert.Equal("", Invariance.Difference(old, now));
        }

        // the length of the edges between triangles that lie back to back
        static double Rim(DMesh3 m) => m.EdgeIndices().Where(e => !m.IsBoundaryEdge(e) && m.GetTriNormal(m.GetEdgeT(e).a).Dot(m.GetTriNormal(m.GetEdgeT(e).b)) < -0.9)
            .Sum(e => m.GetEdgePoint(e, 0).Distance(m.GetEdgePoint(e, 1)));

        class Watch : Reducer
        {
            public double Farthest;
            public int Collapses;
            public Watch(DMesh3 m) : base(m) { CheckSelfIntersections = false; }
            protected override ProcessResult CollapseEdge(int e, Vector3d p, out int kept)
            {
                Index2i ev = mesh.GetEdgeV(e);
                Vector3d mid = 0.5 * (mesh.GetVertex(ev.a) + mesh.GetVertex(ev.b));
                double allowed = 4 * Math.Max(mesh.GetVertex(ev.a).Distance(mesh.GetVertex(ev.b)), mesh.VtxVerticesItr(ev.a).Concat(mesh.VtxVerticesItr(ev.b)).Max(v => mesh.GetVertex(v).Distance(mid)));
                ProcessResult result = base.CollapseEdge(e, p, out kept);
                if (result == ProcessResult.Ok_Collapsed) {
                    Collapses++;
                    Farthest = Math.Max(Farthest, mesh.GetVertex(kept).Distance(mid) / allowed);
                }
                return result;
            }
        }

        // every single collapse, whatever its planes are: with the rims free, the planes of the leaves meet far away
        [Theory]
        [InlineData(0.1)]
        [InlineData(1.0)]
        public void NewVertex_StaysNearItsEdge(double bend)
        {
            DMesh3 m = Leaves(20, 12, 6, bend, 4);
            Watch now = new Watch(new DMesh3(m)) { RimDot = -1, PreserveBoundaryShape = false }, old = new Watch(new DMesh3(m)) { RimDot = -1, PreserveBoundaryShape = false, LimitOptimalPoint = false };
            now.ReduceToTriangleCount(m.TriangleCount / 3);
            old.ReduceToTriangleCount(m.TriangleCount / 3);
            Assert.True(now.Collapses > 500 && now.Farthest <= 1 + 1e-9, $"{now.Farthest}");
            Assert.True(old.Farthest > 1.5, $"{old.Farthest}");
        }

        [Fact]
        public void Balls_AreReducedAsBefore()
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube { EdgeVertices = 24 }.Generate().MakeDMesh(), now = new DMesh3(m), old = new DMesh3(m);
            Reduce(now, 0.2);
            Reduce(old, 0.2, Old);
            Assert.Equal("", Invariance.Difference(old, now));
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void Leaves_InEveryFrame(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 m = Leaves(10, 12, 6, 0.3), reference = new DMesh3(m), moved = Invariance.Transformed(m, s), input = new DMesh3(moved);
            Reducer r0 = Reduce(reference, 0.5), r = Reduce(moved, 0.5);
            Assert.True(r.TargetReached);
            double size = input.GetBounds().DiagonalLength;
            Assert.True(Largest(input, moved) < 0.004, $"{Largest(input, moved)}");
            if (s == Similarity.Pow2Small || s == Similarity.Pow2Large) {
                Assert.Equal("", Invariance.Difference(reference, Invariance.MappedBack(moved, s)));
                Assert.Equal(r0.LargestErrorEstimate / m.GetBounds().DiagonalLength, r.LargestErrorEstimate / size);
            } else
                Assert.InRange(r.LargestErrorEstimate / size, 0.5 * r0.LargestErrorEstimate / m.GetBounds().DiagonalLength, 2 * r0.LargestErrorEstimate / m.GetBounds().DiagonalLength);
        }

        // beyond an extent of 2^32 the quadrics are in a frame of their own
        [Theory]
        [InlineData(1099511627776.0)]
        [InlineData(1 / 1099511627776.0)]
        public void ExtremeSizes_GiveTheScaledResult(double scale)
        {
            DMesh3 m = Leaves(10, 12, 6, 0.3), reference = new DMesh3(m), scaled = new DMesh3(m);
            foreach (int v in m.VertexIndices())
                scaled.SetVertex(v, scale * m.GetVertex(v));
            Reducer r0 = Reduce(reference, 0.4), r = Reduce(scaled, 0.4);
            foreach (int v in scaled.VertexIndices())
                scaled.SetVertex(v, scaled.GetVertex(v) / scale);
            Assert.True(r0.LargestErrorEstimate > 0);
            Assert.Equal(r0.LargestErrorEstimate, r.LargestErrorEstimate / scale, 1e-9 * r0.LargestErrorEstimate);
            Assert.Equal(reference.TriangleCount, scaled.TriangleCount);
            Assert.True(Largest(m, scaled) < 0.004);
        }

        [Fact]
        public void Estimate_FollowsTheTrueDistance()
        {
            foreach (double share in new[] { 0.3, 0.1, 0.02 }) {
                DMesh3 m = new Sphere3Generator_NormalizedCube { EdgeVertices = 24 }.Generate().MakeDMesh(), c = new DMesh3(m);
                Reducer r = Reduce(c, share);
                double estimate = r.LargestErrorEstimate / m.GetBounds().DiagonalLength, d = Largest(m, c);
                Assert.True(estimate > d / 6 && estimate < 1.5 * d, $"{share}: {estimate} for {d}");
            }
        }

        // a mesh of small closed parts cannot have fewer than four triangles for each: the parts lose their shape, and the result says so
        [Fact]
        public void CountOutOfReach_IsSaid()
        {
            DMesh3 m = new DMesh3(false);
            for (int i = 0; i < 6; ++i)
                MeshEditor.Append(m, Moved(new Sphere3Generator_NormalizedCube { EdgeVertices = 6 }.Generate().MakeDMesh(), 3.0 * i));
            DMesh3 c = new DMesh3(m);
            var r = new Reducer(c);
            Assert.True(r.TargetReached && r.LargestErrorEstimate == 0);
            r.ReduceToTriangleCount(m.TriangleCount / 2);
            double small = r.LargestErrorEstimate;
            Assert.True(r.TargetReached && small > 0);
            r.ReduceToTriangleCount(5);
            Assert.False(r.TargetReached);
            Assert.True(c.TriangleCount >= 24 && r.LargestErrorEstimate > 5 * small, $"{c.TriangleCount} {r.LargestErrorEstimate} {small}");
            r.ReduceToVertexCount(5);
            Assert.False(r.TargetReached);
            r.ReduceToVertexCount(c.VertexCount);
            Assert.True(r.TargetReached && r.LargestErrorEstimate == 0);
            r.ReduceToTriangleCount(5);
            r.ReduceToMaxQuadricError(1e-12);
            Assert.True(r.TargetReached);
            r.ReduceToTriangleCount(5);
            Assert.False(r.TargetReached);
            r.FastCollapsePass(1e-9);
            Assert.True(r.TargetReached && r.LargestErrorEstimate == 0);
        }

        static DMesh3 Moved(DMesh3 m, double x)
        {
            MeshTransforms.Translate(m, new Vector3d(x, 0, 0));
            return m;
        }

        // open and flat: nothing in the planes of the triangles holds the border
        [Theory]
        [InlineData(0)]
        [InlineData(1000000)]
        public void PartitionedReducer_KeepsTheBorderInPlace(int minTriangles)
        {
            const int n = 70;
            var m = new DMesh3(false);
            for (int j = 0; j <= n; ++j)
                for (int i = 0; i <= n; ++i)
                    m.AppendVertex(new Vector3d(i, j, 0.3 * Math.Sin(0.2 * i)));
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i) {
                    int a = j * (n + 1) + i;
                    m.AppendTriangle(a, a + 1, a + n + 2);
                    m.AppendTriangle(a, a + n + 2, a + n + 1);
                }
            double e = 0.05;
            DMesh3 first = null;
            foreach (int threads in new[] { 1, 4 }) {
                var pr = new PartitionedReducer { MinTriangles = minTriangles, MaxThreads = threads, Configure = r => r.AreaWeightedQuadrics = false };
                DMesh3 c = pr.Reduce(m, e * e);
                Assert.Equal(minTriangles == 0, pr.UsedPartition);
                Assert.True(c.TriangleCount < m.TriangleCount / 8, $"{c.TriangleCount}");
                Assert.True(Largest(m, c) < 0.01, $"{Largest(m, c)}");
                Assert.InRange(c.BoundaryEdgeIndices().Count(), 4, 2 * n);
                Assert.Equal("", Invariance.Difference(first = first ?? c, c));
            }
        }
    }
}
