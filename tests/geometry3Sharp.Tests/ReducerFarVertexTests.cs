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
                            bool first = (i < nu / 2.0) == (j < nv / 2.0) != (otherDiagonals && g == back);     // (else no triangle has three vertices on the rim)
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
            // (each edge of the rim is found, also beside a triangle whose three vertices are on it)
            foreach (bool turned in new[] { false, true }) {
                m = Leaves(20, 12, 6, 0.3, 3, turned);
                Assert.Equal(20 * (2 * 12 + 6), new Reducer(m).find_rims().Count);
                var other = new DMesh3(false);      // (the other side's triangles first)
                foreach (int v in m.VertexIndices()) other.AppendVertex(m.GetVertex(v));
                foreach (int t in m.TriangleIndices().Reverse()) other.AppendTriangle(m.GetTriangle(t));
                Assert.Equal(20 * (2 * 12 + 6), new Reducer(other).find_rims().Count);
            }
        }

        // the sides are not exactly at the same places, eg after a conversion or a slight move of every vertex
        [Theory]
        [InlineData(0.001)]
        [InlineData(0.004)]
        public void SidesThatDifferALittle_KeepTheirRimToo(double move)
        {
            DMesh3 m = Leaves(20, 12, 6, 0.3);
            var rnd = new Random(5);
            double edge = 0.1;
            foreach (int v in m.VertexIndices())
                m.SetVertex(v, m.GetVertex(v) + move * edge * new Vector3d(rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5));
            DMesh3 now = new DMesh3(m), old = new DMesh3(m);
            Reduce(now, 0.5);
            Reduce(old, 0.5, Old);
            double d = Largest(m, now), before = Largest(m, old);
            Assert.True(d < 0.0025 && before > 5 * d, $"{before} before, {d} now");
        }

        // a closed ball where single vertices were pushed over a neighbour, as in scans and noisy meshes: triangles lie back to back there too, but nothing has two
        // sides. Held like rims, the folds stayed and crossed the surface around them, and the ball lost up to a quarter of its volume
        [Theory]
        [InlineData(300, 0.3, 0.1, false)]
        [InlineData(100, 1.3, 0.03, false)]
        [InlineData(30, 1.3, 0.03, false)]
        [InlineData(100, 1.3, 0.03, true)]
        public void FoldsInAClosedMesh_AreReducedAsBefore(int every, double push, double share, bool shortEdges)
        {
            DMesh3 m = FoldedBall(every, push);
            if (shortEdges) {       // (a vertex close to the third one, but joined to it: no second side)
                bool folded(int e) { Index2i t = m.GetEdgeT(e); return m.GetTriNormal(t.a).Dot(m.GetTriNormal(t.b)) < -0.99; }
                foreach (int v in m.EdgeIndices().Where(folded).Select(e => m.GetEdgeOpposingV(e).a).Distinct().ToArray()) {
                    int f = m.VtxEdgesItr(v).OrderByDescending(e => m.GetEdgePoint(e, 0).Distance(m.GetEdgePoint(e, 1))).First();
                    Assert.Equal(MeshResult.Ok, m.SplitEdge(f, out _, m.GetEdgeV(f).a == v ? 0.001 : 0.999));
                }
                Assert.Empty(new Reducer(m).find_rims());
            }
            Assert.True(m.IsClosed() && Rim(m) > 0);
            DMesh3 now = new DMesh3(m), old = new DMesh3(m);
            Reducer r = Reduce(now, share, x => x.CheckSelfIntersections = true), before = Reduce(old, share, x => { x.CheckSelfIntersections = true; Old(x); });
            Assert.Equal(before.CheckStatus, r.CheckStatus);
            Assert.Equal("", Invariance.Difference(old, now));
        }

        static DMesh3 FoldedBall(int every, double push)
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
            return m;
        }

        // the same ball stored twice at one place, also with the copy inside out: each vertex has a double, but it belongs to the copy
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void FoldsInABodyStoredTwice_AreReducedAsBefore(bool insideOut)
        {
            DMesh3 m = FoldedBall(30, 1.3), copy = new DMesh3(m);
            if (insideOut)
                copy.ReverseOrientation();
            MeshEditor.Append(m, copy);
            Assert.True(Rim(m) > 0);
            Assert.Empty(new Reducer(m).find_rims());
            DMesh3 now = new DMesh3(m), old = new DMesh3(m);
            Reduce(now, 0.03);
            Reduce(old, 0.03, Old);
            Assert.Equal("", Invariance.Difference(old, now));
        }

        // the search by sorted directions finds what a look at every pair of vertices finds: leaves with exact and with slightly moved sides, a ball with folds,
        // a ribbon that runs back over itself
        [Theory]
        [InlineData(0)]
        [InlineData(0.004)]
        [InlineData(0.02)]
        [InlineData(0.05)]
        public void Rims_AreThoseOfThePlainSearch(double move)
        {
            DMesh3 m = Leaves(6, 12, 6, 0.3), ball = FoldedBall(30, 0.3);
            var rnd = new Random(8);
            MeshEditor.Append(m, ball);
            MeshEditor.Append(m, Ribbon(40, 2));
            foreach (int v in m.VertexIndices())
                m.SetVertex(v, m.GetVertex(v) + 0.1 * move * new Vector3d(rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5));
            var part = new int[m.MaxVertexID];
            var parts = new MeshConnectedComponents(m);
            parts.FindConnectedT();
            for (int i = 0; i < parts.Count; ++i)
                foreach (int t in parts[i].Indices)
                    foreach (int v in m.GetTriangle(t).array)
                        part[v] = i;
            Vector3d facing(int v) => m.VtxTrianglesItr(v).Select(m.GetTriNormal).Aggregate(Vector3d.Zero, (x, y) => x + y);
            bool isDouble(int v, int e) {
                var line = new Line3d(m.GetEdgePoint(e, 0), (m.GetEdgePoint(e, 1) - m.GetEdgePoint(e, 0)).Normalized);
                double gap = 0.01 * Math.Sqrt(line.DistanceSquared(m.GetVertex(v)));
                return m.VertexIndices().Any(o => o != v && part[o] == part[v] && m.GetVertex(o).Distance(m.GetVertex(v)) <= gap && m.FindEdge(o, v) == DMesh3.InvalidID && facing(o).Dot(facing(v)) < 0);
            }
            var plain = m.EdgeIndices().Where(e => !m.IsBoundaryEdge(e) && m.GetTriNormal(m.GetEdgeT(e).a).Dot(m.GetTriNormal(m.GetEdgeT(e).b)) < -0.99
                && (isDouble(m.GetEdgeOpposingV(e).a, e) || isDouble(m.GetEdgeOpposingV(e).b, e))).ToList();
            Assert.True(plain.Count > (move > 0.01 ? 0 : 150), $"{plain.Count}");
            Assert.Equal(plain, new Reducer(m).find_rims());
        }

        // a flat ribbon of n pieces in the plane square to the first direction of the search, welded along both long sides; layers: it runs back over itself
        static DMesh3 Ribbon(int n, int layers = 1)
        {
            var m = new DMesh3(false);
            Vector3d along = new Vector3d(0.5341, 0.6173, 0.5777), x = along.UnitCross(Vector3d.AxisZ), y = along.UnitCross(x);
            int[,] front = new int[n * layers + 1, 3], back = new int[n * layers + 1, 3];
            for (int i = 0; i <= n * layers; ++i)
                for (int j = 0; j < 3; ++j) {
                    int k = i % (2 * n);
                    Vector3d p = 0.1 * ((k <= n ? k : 2 * n - k) * x + j * y);
                    front[i, j] = m.AppendVertex(p);
                    back[i, j] = j == 1 ? m.AppendVertex(p) : front[i, j];
                }
            for (int i = 0; i < n * layers; ++i)
                for (int j = 0; j < 2; ++j)
                    foreach (int[,] g in new[] { front, back }) {
                        int a = g[i, j], b = g[i + 1, j], c = g[i + 1, j + 1], d = g[i, j + 1];
                        foreach (Index3i t in j == 0 ? new[] { new Index3i(a, b, c), new Index3i(a, c, d) } : new[] { new Index3i(a, b, d), new Index3i(b, c, d) })
                            Assert.True((g == front ? m.AppendTriangle(t.a, t.b, t.c) : m.AppendTriangle(t.a, t.c, t.b)) >= 0);
                    }
            return m;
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
            public int Triangles => mesh.TriangleCount;
            public double Farthest;     // outside the box, as a share of its diagonal
            readonly AxisAlignedBox3d box;
            public Watch(DMesh3 m) : base(m) { CheckSelfIntersections = false; box = m.GetBounds(); }
            protected override ProcessResult CollapseEdge(int e, Vector3d p, out int kept)
            {
                ProcessResult result = base.CollapseEdge(e, p, out kept);
                if (result == ProcessResult.Ok_Collapsed) {
                    Vector3d d = mesh.GetVertex(kept) - box.Center, half = 0.5 * box.Diagonal;
                    Farthest = Math.Max(Farthest, Math.Max(Math.Abs(d.x) - half.x, Math.Max(Math.Abs(d.y) - half.y, Math.Abs(d.z) - half.z)) / box.DiagonalLength);
                }
                return result;
            }
        }

        // the lower part of a pyramid, open at the top: with its border free, the planes of its sides meet at the missing tip, at no error. The tip is taken if it is
        // outside the box by less than a tenth of the diagonal
        [Theory]
        [InlineData(0.2, 1, 24)]
        [InlineData(0.4, 1, 24)]
        [InlineData(0.4, 1024, 24)]
        [InlineData(0.4, 1 / 1099511627776.0, 24)]
        [InlineData(0.0, 1, 0.13 * 3)]
        [InlineData(0.0, 1 / 1099511627776.0, 0.13 * 3)]
        [InlineData(0.0, 1, 0.08 * 3)]
        [InlineData(0.0, 1 / 1099511627776.0, 0.08 * 3)]
        public void NewVertex_StaysInsideTheBoxOrNearIt(double turn, double scale, double tipAboveBox)
        {
            DMesh3 m = Pyramid(8, turn, scale, tipAboveBox);
            Watch now = new Watch(new DMesh3(m)) { PreserveBoundaryShape = false }, old = new Watch(new DMesh3(m)) { PreserveBoundaryShape = false, LimitOptimalPoint = false };
            now.ReduceToTriangleCount(8);
            old.ReduceToTriangleCount(8);
            double tip = tipAboveBox * scale / m.GetBounds().DiagonalLength;
            Assert.InRange(old.Farthest, 0.9 * tip, 1.1 * tip);
            if (tip < 0.1)
                Assert.Equal(old.Farthest, now.Farthest);
            else
                Assert.True(now.Farthest <= 0.1 + 1e-9, $"{now.Farthest}");
            // (an edge whose best point is refused is collapsed onto itself instead of staying)
            Assert.True(now.Triangles <= 8, $"{now.Triangles}");
        }

        static DMesh3 Pyramid(int n, double turn, double scale, double tipAboveBox)
        {
            var m = new DMesh3(false);
            for (int j = 0; j <= n; ++j)
                for (int i = 0; i < 4 * n; ++i) {
                    double r = 1 - j / (n * (1 + tipAboveBox)), t = 2.0 * (i % n) / n - 1;
                    Vector2d q = i < n ? new Vector2d(t, -1) : i < 2 * n ? new Vector2d(1, t) : i < 3 * n ? new Vector2d(-t, 1) : new Vector2d(-1, -t);
                    m.AppendVertex(scale * new Vector3d(30 + r * (q.x * Math.Cos(turn) - q.y * Math.Sin(turn)), r * (q.x * Math.Sin(turn) + q.y * Math.Cos(turn)), (double)j / n));
                }
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < 4 * n; ++i) {
                    int a = j * 4 * n + i, b = j * 4 * n + (i + 1) % (4 * n);
                    m.AppendTriangle(a, b, b + 4 * n);
                    m.AppendTriangle(a, b + 4 * n, a + 4 * n);
                }
            return m;
        }

        // the last step of the partitioned reduction works on a mesh of its own, whose box counts there
        [Fact]
        public void PartitionedReducer_HasTheLimitToo()
        {
            DMesh3 m = Pyramid(40, 0, 1, 24);
            var pr = new PartitionedReducer { MinTriangles = 0, Configure = r => { r.AreaWeightedQuadrics = false; r.BoundaryQuadricWeight = 0; } };
            DMesh3 c = pr.Reduce(m, 1e-4);
            Assert.True(pr.UsedPartition);
            AxisAlignedBox3d box = m.GetBounds();
            double d = c.Vertices().Max(p => box.Distance(p)) / box.DiagonalLength;
            Assert.True(d < 0.25, $"{d}, {c.TriangleCount} triangles");
        }

        class FarPlane : IProjectionTarget
        {
            public Vector3d Project(Vector3d p, int id = -1) => new Vector3d(p.x, p.y, 5);
        }

        // a projection target decides where the vertices lie, also far outside the box
        [Fact]
        public void PointsProjectedOnATarget_AreNotLimited()
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube { EdgeVertices = 10 }.Generate().MakeDMesh();
            new MergeCoincidentEdges(m).Apply();
            m = new DMesh3(m, true);
            DMesh3 now = new DMesh3(m), old = new DMesh3(m);
            foreach (DMesh3 c in new[] { now, old }) {
                var r = new Reducer(c) { ProjectionMode = Reducer.TargetProjectionMode.Inline, CheckSelfIntersections = false, LimitOptimalPoint = c == now };
                r.SetProjectionTarget(new FarPlane());
                r.ReduceToTriangleCount(m.TriangleCount - 40);
            }
            Assert.Contains(now.Vertices(), p => p.z == 5);
            Assert.Equal("", Invariance.Difference(old, now));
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
            double estimate = r.LargestErrorEstimate;       // (read before the mesh is changed)
            foreach (int v in scaled.VertexIndices())
                scaled.SetVertex(v, scaled.GetVertex(v) / scale);
            Assert.True(r0.LargestErrorEstimate > 0);
            Assert.Equal(r0.LargestErrorEstimate, estimate / scale, 1e-9 * r0.LargestErrorEstimate);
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
            var r = new Reducer(c) { KeepShape = false };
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

        // the target of a constraint takes a line of vertices out of the box: an edge between two of them must not go back into the queue again and again
        [Theory]
        [InlineData(810)]
        [InlineData(1939)]
        [InlineData(2598)]
        public void EdgesThatATargetTookOutOfTheBox_AreNotPutBackForEver(int seed)
        {
            var r = new Random(seed);
            var gen = new Sphere3Generator_NormalizedCube() { EdgeVertices = 4 };
            gen.Generate();
            DMesh3 m = gen.MakeDMesh();
            var target = new WavyPlane() { Height = 1.4 + 0.5 * r.NextDouble(), Wave = 0.05 * r.NextDouble() };
            var c = new MeshConstraints();
            int cur = 0;
            foreach (int v in m.VertexIndices())
                if (r.Next(m.VertexCount) == 0)
                    cur = v;
            var line = new HashSet<int> { cur };
            var dir = new Vector3d(r.NextDouble() - 0.5, r.NextDouble() - 0.5, r.NextDouble() - 0.5);
            c.SetOrUpdateVertexConstraint(cur, new VertexConstraint(target));
            for (int k = 0; k < 14; ++k) {
                int best = -1;
                double bestDot = -9;
                foreach (int n in m.VtxVerticesItr(cur)) {
                    double d = (m.GetVertex(n) - m.GetVertex(cur)).Normalized.Dot(dir);
                    if (line.Contains(n) == false && m.VtxVerticesItr(n).Count(line.Contains) == 1 && d > bestDot) {
                        bestDot = d;
                        best = n;
                    }
                }
                if (best < 0)
                    break;
                dir = (m.GetVertex(best) - m.GetVertex(cur)).Normalized;
                c.SetOrUpdateVertexConstraint(best, new VertexConstraint(target));
                c.SetOrUpdateEdgeConstraint(m.FindEdge(cur, best), new EdgeConstraint(EdgeRefineFlags.NoConstraint, target));
                line.Add(best);
                cur = best;
            }
            int polls = 0;
            var reducer = new Reducer(m) { PreventFoldOver = false, Progress = new ProgressCancel(() => ++polls > 100000) };
            reducer.SetExternalConstraints(c);
            reducer.ReduceToTriangleCount(4 + r.Next(20));
            Assert.True(polls < 10000, $"{polls} polls");
            Assert.True(m.CachedBounds.Max.z > 1.35, "no vertex left the box: the test checks nothing");
        }

        class WavyPlane : IProjectionTarget
        {
            public double Height, Wave;
            public Vector3d Project(Vector3d p, int id = -1) => new Vector3d(0.9 * p.x, 0.9 * p.y, Height + Wave * Math.Sin(5 * p.x + 7 * p.y));
        }

        // (assertions on wall time run alone, WallClockGuardTests)
        [Collection(WallClockCollection.Name)]
        public class OnTheClock
        {
            // all vertices are at one height of a search direction: the search must not look at all of them for each rim edge (it took a minute)
            [Fact]
            public void Rims_AreFoundFastInAFlatModel()
            {
                DMesh3 m = Ribbon(25000);
                var watch = System.Diagnostics.Stopwatch.StartNew();
                Assert.Equal(50000, new Reducer(m).find_rims().Count);
                Assert.True(watch.Elapsed.TotalSeconds < 2, $"{watch.Elapsed.TotalSeconds:F1} s");
            }

            // the target of a constraint takes the middle row of a sheet far out of its box: the edges between such vertices are never too far outside (they would come
            // back into the queue forever)
            [Fact]
            public void RowOnATargetFarAway_IsReduced()
            {
                const int n = 12;
                var m = new DMesh3(false);
                for (int j = 0; j <= n; ++j)
                    for (int i = 0; i <= n; ++i)
                        m.AppendVertex(new Vector3d(i, j, 0) / n);
                for (int j = 0; j < n; ++j)
                    for (int i = 0; i < n; ++i) {
                        int a = j * (n + 1) + i;
                        m.AppendTriangle(a, a + 1, a + n + 2);
                        m.AppendTriangle(a, a + n + 2, a + n + 1);
                    }
                var constraints = new MeshConstraints();
                var plane = new FarPlane();
                for (int i = 1; i < n; ++i) {
                    int v = n / 2 * (n + 1) + i;
                    constraints.SetOrUpdateVertexConstraint(v, new VertexConstraint(plane));
                    if (i > 1)
                        constraints.SetOrUpdateEdgeConstraint(m.FindEdge(v - 1, v), new EdgeConstraint(EdgeRefineFlags.NoConstraint, plane));
                }
                var watch = System.Diagnostics.Stopwatch.StartNew();
                var r = new Reducer(m) { MinimizeQuadricPositionError = false, CheckSelfIntersections = false, Progress = new ProgressCancel(() => watch.Elapsed.TotalSeconds > 3) };
                r.SetExternalConstraints(constraints);
                r.ReduceToTriangleCount(4);
                Assert.True(watch.Elapsed.TotalSeconds < 3, $"{m.TriangleCount} left");
                Assert.True(m.Vertices().Count(p => p.z == 5) is > 0 and < 3, $"{m.Vertices().Count(p => p.z == 5)} on the target");
            }
        }
    }
}
