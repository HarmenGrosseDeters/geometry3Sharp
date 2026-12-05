using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// LiepaHoleFill: the triangulation of the loop with the smallest largest dihedral angle (then area), checked against a
    /// brute-force enumeration of all triangulations of small loops; validity, failure paths, frame invariance and the
    /// MeshAutoRepair mode.
    /// </summary>
    public class LiepaHoleFillTests
    {
        // a hole by removing the triangles whose centroid is near a point; ids keep their gaps
        static DMesh3 Hole(DMesh3 m, Vector3d near, double radius)
        {
            foreach (int t in m.TriangleIndices().ToList())
                if (m.GetTriCentroid(t).Distance(near) < radius) m.RemoveTriangle(t, true, false);
            return m;
        }

        static DMesh3 Sphere(int edgeVertices = 10)
        {
            var g = new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = edgeVertices }; g.Generate();
            return g.MakeDMesh();
        }

        static DMesh3 NoisyPlane(int n, int seed)
        {
            var m = new DMesh3();
            var rnd = new Random(seed);
            int[,] id = new int[n, n];
            for (int j = 0; j < n; ++j) for (int i = 0; i < n; ++i)
                id[i, j] = m.AppendVertex(new Vector3d(i, j, 0.3 * rnd.NextDouble()));
            for (int j = 0; j + 1 < n; ++j) for (int i = 0; i + 1 < n; ++i) {
                m.AppendTriangle(id[i, j], id[i + 1, j], id[i + 1, j + 1]);
                m.AppendTriangle(id[i, j], id[i + 1, j + 1], id[i, j + 1]);
            }
            return m;
        }

        // an annulus in the plane z = 0 whose inner boundary is a regular polygon with k vertices (the hole)
        static DMesh3 Annulus(int k) => Annulus(Enumerable.Range(0, k).Select(i => 2 * Math.PI * i / k).ToArray());

        // the same with the inner polygon's vertices at the given increasing angles on the unit circle
        static DMesh3 Annulus(double[] angles)
        {
            int k = angles.Length;
            var m = new DMesh3();
            int[] a = new int[k], b = new int[k];
            for (int i = 0; i < k; ++i) {
                double t = angles[i];
                a[i] = m.AppendVertex(new Vector3d(Math.Cos(t), Math.Sin(t), 0));
                b[i] = m.AppendVertex(new Vector3d(2 * Math.Cos(t), 2 * Math.Sin(t), 0));
            }
            for (int i = 0; i < k; ++i) {
                int j = (i + 1) % k;
                m.AppendTriangle(a[i], b[i], b[j]);
                m.AppendTriangle(a[i], b[j], a[j]);
            }
            return m;
        }

        static EdgeLoop InnerLoop(DMesh3 m) =>
            new MeshBoundaryLoops(m).Loops.OrderBy(l => l.Vertices.Min()).First();

        static EdgeLoop SmallestLoop(DMesh3 m) =>
            new MeshBoundaryLoops(m).Loops.OrderBy(l => l.VertexCount).ThenBy(l => l.Vertices.Min()).First();

        static double Angle(Vector3d a, Vector3d b)
        {
            Vector3d na = a.Normalized, nb = b.Normalized;
            if (a.Length == 0 || b.Length == 0) return 0;
            return Math.Atan2(na.Cross(nb).Length, na.Dot(nb));
        }

        // ---- brute-force oracle: every triangulation of the polygon V[0..n-1] (indices i < m < j, triangle (i, j, m))

        static List<List<Index3i>> All(int i, int j)
        {
            var res = new List<List<Index3i>>();
            if (j - i < 2) { res.Add(new List<Index3i>()); return res; }
            for (int m = i + 1; m < j; ++m)
                foreach (var l in All(i, m))
                    foreach (var r in All(m, j)) {
                        var t = new List<Index3i>(l); t.AddRange(r); t.Add(new Index3i(i, j, m));
                        res.Add(t);
                    }
            return res;
        }

        // the largest dihedral angle and the area of a triangulation (local indices) of the loop
        static (double angle, double area) Weight(DMesh3 m, int[] V, List<Index3i> tris)
        {
            int n = V.Length;
            Vector3d P(int k) => m.GetVertex(V[k]);
            Vector3d N(Index3i t) => (P(t.b) - P(t.a)).Cross(P(t.c) - P(t.a));
            var byEdge = new Dictionary<(int, int), List<Vector3d>>();
            double area = 0;
            foreach (var t in tris) {
                Vector3d nn = N(t);
                area += 0.5 * nn.Length;
                foreach (var e in new[] { (t.a, t.b), (t.b, t.c), (t.c, t.a) }) {
                    var key = (Math.Min(e.Item1, e.Item2), Math.Max(e.Item1, e.Item2));
                    if (!byEdge.TryGetValue(key, out var l)) byEdge[key] = l = new List<Vector3d>();
                    l.Add(nn);
                }
            }
            double worst = 0;
            foreach (var kv in byEdge) {
                var (a, b) = kv.Key;
                bool loopEdge = (b - a == 1) || (a == 0 && b == n - 1);
                if (loopEdge) {
                    int eid = m.FindEdge(V[a], V[b]);
                    Index2i et = m.GetEdgeT(eid);
                    worst = Math.Max(worst, Angle(kv.Value[0], m.GetTriNormal(et.a)));
                } else {
                    Assert.Equal(2, kv.Value.Count);
                    worst = Math.Max(worst, Angle(kv.Value[0], kv.Value[1]));
                }
            }
            return (worst, area);
        }

        public static IEnumerable<object[]> SmallHoles()
        {
            yield return new object[] { "sphere-a" };
            yield return new object[] { "sphere-b" };
            yield return new object[] { "plane-a" };
            yield return new object[] { "plane-b" };
            yield return new object[] { "box-edge" };
        }

        static DMesh3 BuildSmall(string name)
        {
            switch (name) {
                case "sphere-a": return Hole(Sphere(), new Vector3d(0.3, 0.2, 0.93).Normalized, 0.22);
                case "sphere-b": return Hole(Sphere(), new Vector3d(-0.6, 0.55, 0.58).Normalized, 0.18);
                case "plane-a": return Hole(NoisyPlane(9, 3), new Vector3d(4.2, 4.4, 0.15), 1.1);
                case "plane-b": return Hole(NoisyPlane(9, 11), new Vector3d(3.6, 4.1, 0.15), 1.3);
                default: {
                    var g = new GridBox3Generator { Box = new Box3d(Vector3d.Zero, Vector3d.One), EdgeVertices = 6 }; g.Generate();
                    return Hole(g.MakeDMesh(), new Vector3d(0.1, 1, 1), 0.3);
                }
            }
        }

        [Theory]
        [MemberData(nameof(SmallHoles))]
        public void SmallLoops_FillIsTheOptimumOfAllTriangulations(string name)
        {
            DMesh3 m = BuildSmall(name);
            EdgeLoop loop = SmallestLoop(m);
            int n = loop.VertexCount;
            Assert.InRange(n, 5, 10);
            int[] V = loop.Vertices.ToArray();

            // the oracle: smallest largest dihedral, then smallest area among those within the tolerance; triangulations with
            // a triangle the filler skips as too thin (collinear loop vertices) are not candidates
            bool Thin(Index3i t) {
                Vector3d a = m.GetVertex(V[t.a]), b = m.GetVertex(V[t.b]), c = m.GetVertex(V[t.c]);
                double emax = Math.Max(a.DistanceSquared(b), Math.Max(b.DistanceSquared(c), c.DistanceSquared(a)));
                return (b - a).Cross(c - a).Length <= LiepaHoleFill.ThinTolerance * emax;
            }
            var all = All(0, n - 1).Where(t => !t.Any(Thin)).Select(t => (tris: t, w: Weight(m, V, t))).ToList();
            Assert.NotEmpty(all);
            double bestAngle = all.Min(x => x.w.angle);
            double bestArea = all.Where(x => x.w.angle <= bestAngle + 1e-7).Min(x => x.w.area);

            var local = new Dictionary<int, int>();
            for (int k = 0; k < n; ++k) local[V[k]] = k;

            // from every start vertex: the closing loop edge (V[n-1], V[0]) of the programme is each loop edge once
            for (int r = 0; r < n; ++r) {
                DMesh3 mr = new DMesh3(m);
                int[] rotated = Enumerable.Range(0, n).Select(k => V[(k + r) % n]).ToArray();
                var fill = new LiepaHoleFill(mr, EdgeLoop.FromVertices(mr, rotated, false));
                Assert.True(fill.Apply(), fill.FailureReason);
                Assert.Equal(n - 2, fill.FillTriangles.Length);
                Assert.Empty(fill.FillVertices);

                var mine = fill.FillTriangles.Select(t => mr.GetTriangle(t))
                    .Select(t => new Index3i(local[t.a], local[t.b], local[t.c])).ToList();
                var w = Weight(mr, V, mine);
                Assert.True(Math.Abs(w.angle - bestAngle) <= 1e-7, $"{name} start {r}: max dihedral {w.angle} vs optimum {bestAngle}");
                Assert.True(w.area <= bestArea * (1 + 1e-7), $"{name} start {r}: area {w.area} vs optimum {bestArea}");
                Assert.True(Math.Abs(fill.MaxDihedralAngle - w.angle) <= 1e-7, $"{name} start {r}: reported {fill.MaxDihedralAngle} vs {w.angle}");

                Assert.True(mr.CheckValidity(false, FailMode.ReturnOnly));
                Assert.True(mr.IsClosed() || name.StartsWith("plane") || name == "box-edge");
                Assert.Equal(0, MeshRepairMetrics.SelfIntersections(mr));
            }
        }

        [Fact]
        public void RegularPolygon_IsFilledFlatWithWellShapedTriangles()
        {
            const int k = 12;
            DMesh3 m = Annulus(k);
            EdgeLoop loop = InnerLoop(m);
            Assert.Equal(k, loop.VertexCount);
            var fill = new LiepaHoleFill(m, loop);
            Assert.True(fill.Apply(), fill.FailureReason);
            Assert.Equal(k - 2, fill.FillTriangles.Length);
            Assert.True(fill.MaxDihedralAngle < 1e-9);
            double minAngle = double.MaxValue, maxAngle = 0;
            foreach (int t in fill.FillTriangles) {
                Vector3d nn = m.GetTriNormal(t);
                Assert.True(Math.Abs(nn.z - 1) < 1e-12, "fill normal " + nn);
                for (int j = 0; j < 3; ++j) {
                    double a = m.GetTriInternalAngleR(t, j) * MathUtil.Rad2Deg;
                    minAngle = Math.Min(minAngle, a); maxAngle = Math.Max(maxAngle, a);
                }
            }
            // every triangulation of a convex polygon has two ears (15, 15, 150 degrees here); none is worse
            Assert.True(minAngle > 15 - 1e-6, "min angle " + minAngle);
            Assert.True(maxAngle < 150 + 1e-6, "max angle " + maxAngle);
            Assert.True(m.CheckValidity(false, FailMode.ReturnOnly));
            Assert.Single(new MeshBoundaryLoops(m).Loops);
        }

        [Theory]
        [InlineData(1)]
        [InlineData(2)]
        [InlineData(3)]
        public void PlanarPolygon_TiesAreDecidedByTheWorstTriangleShape(int seed)
        {
            // an irregular convex 9-gon: every triangulation is flat and has the same area, the worst shape decides
            var rnd = new Random(seed);
            double[] steps = Enumerable.Range(0, 9).Select(_ => 0.3 + rnd.NextDouble()).ToArray();
            double sum = steps.Sum(), acc = 0;
            double[] angles = steps.Select(s => { double t = acc; acc += 2 * Math.PI * s / sum; return t; }).ToArray();
            DMesh3 m = Annulus(angles);
            EdgeLoop loop = InnerLoop(m);
            int[] V = loop.Vertices.ToArray();
            int n = V.Length;
            Assert.Equal(9, n);
            double Shape(Index3i t) {
                Vector3d a = m.GetVertex(V[t.a]), b = m.GetVertex(V[t.b]), c = m.GetVertex(V[t.c]);
                double e = Math.Max(a.DistanceSquared(b), Math.Max(b.DistanceSquared(c), c.DistanceSquared(a)));
                return e / (0.5 * (b - a).Cross(c - a).Length);
            }
            var worst = All(0, n - 1).Select(tris => tris.Max(Shape)).ToList();
            double best = worst.Min();
            Assert.True(worst.Max() > best * 1.01, "the polygon must not be a tie in shape");

            var fill = new LiepaHoleFill(m, loop);
            Assert.True(fill.Apply(), fill.FailureReason);
            var local = new Dictionary<int, int>();
            for (int k = 0; k < n; ++k) local[V[k]] = k;
            double mine = fill.FillTriangles.Select(t => m.GetTriangle(t))
                .Select(t => new Index3i(local[t.a], local[t.b], local[t.c])).Max(Shape);
            Assert.True(mine <= best * (1 + 1e-9), $"worst shape {mine} vs optimum {best}");
        }

        [Theory]
        [InlineData(0)]
        [InlineData(1)]
        public void ChordThatIsAlreadyAnEdge_IsNotUsed(int first)
        {
            // a square hole whose diagonal (first, first + 2) is an edge of a closed tetrahedron standing on it: the fill
            // must use the other diagonal (the tetrahedron touches the hole only in the two vertices, the loop stays simple)
            DMesh3 m = Annulus(4);
            EdgeLoop loop = InnerLoop(m);
            int[] V = loop.Vertices.ToArray();
            int chordA = V[first], chordB = V[first + 2];
            Vector3d mid = 0.5 * (m.GetVertex(chordA) + m.GetVertex(chordB));
            int a = m.AppendVertex(mid + new Vector3d(0.1, 0, 1)), b = m.AppendVertex(mid + new Vector3d(-0.1, 0.1, 2));
            foreach (Index3i t in new[] { new Index3i(chordA, chordB, a), new Index3i(chordA, b, chordB),
                                          new Index3i(chordA, a, b), new Index3i(chordB, b, a) })
                Assert.True(m.AppendTriangle(t) >= 0);
            Assert.NotEqual(DMesh3.InvalidID, m.FindEdge(chordA, chordB));
            loop = InnerLoop(m);
            Assert.Equal(V, loop.Vertices);

            var fill = new LiepaHoleFill(m, loop);
            Assert.True(fill.Apply(), fill.FailureReason);
            Assert.Equal(2, fill.FillTriangles.Length);
            foreach (int t in fill.FillTriangles) {
                Index3i tri = m.GetTriangle(t);
                bool hasA = tri.a == chordA || tri.b == chordA || tri.c == chordA;
                bool hasB = tri.a == chordB || tri.b == chordB || tri.c == chordB;
                Assert.False(hasA && hasB, "fill uses the existing chord");
            }
            Assert.True(m.CheckValidity(true, FailMode.ReturnOnly));
            Assert.Single(new MeshBoundaryLoops(m).Loops);
        }

        [Fact]
        public void FillThatIntersectsTheMesh_IsRefusedAndTheMeshIsUnchanged()
        {
            DMesh3 m = Annulus(8);
            EdgeLoop loop = InnerLoop(m);
            // a triangle standing through the middle of the hole: every fill intersects it
            m.AppendTriangle(m.AppendVertex(new Vector3d(-0.5, -0.5, -0.5)), m.AppendVertex(new Vector3d(0.5, 0.5, -0.5)), m.AppendVertex(new Vector3d(0, 0, 1)));
            loop = InnerLoop(m);
            var before = new DMesh3(m);
            var fill = new LiepaHoleFill(m, loop);
            Assert.False(fill.Apply());
            Assert.Contains("intersects", fill.FailureReason);
            Assert.Empty(fill.FillTriangles);
            Assert.Equal(before.TriangleCount, m.TriangleCount);
            Assert.Equal(before.VertexCount, m.VertexCount);
            foreach (int t in before.TriangleIndices())
                Assert.True(m.IsTriangle(t) && m.GetTriangle(t) == before.GetTriangle(t));
            Assert.True(m.CheckValidity(false, FailMode.ReturnOnly));

            // without the check the same hole is filled
            Assert.True(new LiepaHoleFill(m, InnerLoop(m)) { CheckFill = false }.Apply());
        }

        [Fact]
        public void LoopAboveTheLimit_IsRefused()
        {
            DMesh3 m = Annulus(40);
            var fill = new LiepaHoleFill(m, InnerLoop(m)) { MaxLoopVertices = 39 };
            int before = m.TriangleCount;
            Assert.False(fill.Apply());
            Assert.Contains("MaxLoopVertices", fill.FailureReason);
            Assert.Equal(before, m.TriangleCount);
            Assert.True(new LiepaHoleFill(m, InnerLoop(m)) { MaxLoopVertices = 40 }.Apply());
        }

        [Fact]
        public void LargeSphereHole_IsClosedAndClean()
        {
            DMesh3 m = Hole(Sphere(24), new Vector3d(0.2, -0.3, 0.93).Normalized, 0.6);
            EdgeLoop loop = SmallestLoop(m);
            Assert.True(loop.VertexCount > 30);
            var fill = new LiepaHoleFill(m, loop);
            Assert.True(fill.Apply(), fill.FailureReason);
            Assert.True(m.IsClosed());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
            Assert.True(Invariance.AllFinite(m));
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void Invariance_SameTriangulationInEveryFrame(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            // sphere-a and plane-a have no tied triangulations; annulus (a regular polygon) and box-edge (planar faces) do
            foreach (string name in new[] { "sphere-a", "plane-a", "box-edge", "annulus" }) {
                bool ties = name == "annulus" || name == "box-edge";
                DMesh3 m0 = name == "annulus" ? Annulus(12) : BuildSmall(name);
                DMesh3 m1 = Invariance.Transformed(m0, s);
                EdgeLoop l0 = name == "annulus" ? InnerLoop(m0) : SmallestLoop(m0);
                EdgeLoop l1 = name == "annulus" ? InnerLoop(m1) : SmallestLoop(m1);
                Assert.Equal(l0.Vertices, l1.Vertices);
                var f0 = new LiepaHoleFill(m0, l0); var f1 = new LiepaHoleFill(m1, l1);
                Assert.True(f0.Apply(), f0.FailureReason);
                Assert.True(f1.Apply(), name + " " + f1.FailureReason);
                string Key(DMesh3 m, int[] tris) => string.Join(";", tris.Select(t => m.GetTriangle(t)).Select(t => {
                    int[] v = new[] { t.a, t.b, t.c }; Array.Sort(v); return string.Join(",", v);
                }).OrderBy(x => x, StringComparer.Ordinal));
                if (s.IsExact || !ties)
                    Assert.Equal(Key(m0, f0.FillTriangles), Key(m1, f1.FillTriangles));
                if (s.IsExact)
                    Assert.Equal(f0.MaxDihedralAngle, f1.MaxDihedralAngle);
                else
                    Assert.True(Math.Abs(f0.MaxDihedralAngle - f1.MaxDihedralAngle) <= 1e-9 + 64 * s.Resolution(2),
                        $"{name} {frame}: {f0.MaxDihedralAngle} vs {f1.MaxDihedralAngle}");
                Assert.Equal(f0.FillTriangles.Length, f1.FillTriangles.Length);
                Assert.Equal(0, MeshRepairMetrics.SelfIntersections(m1));
                Assert.True(Invariance.AllFinite(m1));
            }
        }

        [Fact]
        public void Deterministic_RepeatedRunsGiveTheSameFill()
        {
            string Run() {
                DMesh3 m = Hole(Sphere(24), new Vector3d(0.2, -0.3, 0.93).Normalized, 0.6);
                var f = new LiepaHoleFill(m, SmallestLoop(m));
                Assert.True(f.Apply());
                return string.Join(";", f.FillTriangles.Select(t => m.GetTriangle(t).ToString()));
            }
            string a = Run();
            Assert.Equal(a, Run());
        }

        [Fact]
        public void MeshAutoRepair_LiepaMode_ClosesHolesCleanly()
        {
            DMesh3 m = Sphere(16);
            Hole(m, new Vector3d(0.3, 0.2, 0.93).Normalized, 0.35);
            Hole(m, new Vector3d(-0.7, 0.1, -0.7).Normalized, 0.45);
            Hole(m, new Vector3d(0.1, -0.95, 0.2).Normalized, 0.2);
            // a 4-vertex hole (two triangles sharing an edge): the trivial-hole branch
            int t0 = m.TriangleIndices().OrderBy(t => m.GetTriCentroid(t).Distance(new Vector3d(-0.2, 0.9, -0.3).Normalized)).First();
            int t1 = m.GetTriNeighbourTris(t0).a;
            m.RemoveTriangle(t0, true, false); m.RemoveTriangle(t1, true, false);
            var loops = new MeshBoundaryLoops(m).Loops;
            Assert.Equal(4, loops.Count);
            Assert.Contains(loops, l => l.VertexCount == 4);

            // the triangles LiepaHoleFill makes on each loop, by vertex positions (the repair compacts the ids)
            DMesh3 direct = new DMesh3(m);
            var expected = new HashSet<string>();
            foreach (EdgeLoop l in new MeshBoundaryLoops(direct).Loops) {
                var f = new LiepaHoleFill(direct, l);
                Assert.True(f.Apply(), f.FailureReason);
                foreach (int t in f.FillTriangles) expected.Add(PositionKey(direct, t));
            }

            var repair = new MeshAutoRepair(new DMesh3(m)) { HoleFillMode = MeshAutoRepair.HoleFillModes.Liepa };
            Assert.True(repair.Apply());
            DMesh3 r = repair.Mesh;
            Assert.True(r.IsClosed());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r));
            Assert.True(Invariance.AllFinite(r));
            // no vertex is added and the fill is the Liepa triangulation
            Assert.Equal(m.VertexCount, r.VertexCount);
            var got = new HashSet<string>(r.TriangleIndices().Select(t => PositionKey(r, t)));
            Assert.Subset(got, expected);
        }

        [Fact]
        public void MeshAutoRepair_LiepaMode_QuadHole_GetsTheLiepaDiagonal()
        {
            // quad holes (two triangles removed) on noisy planes: the first whose minimal fill differs from the Liepa
            // fill (MinimalHoleFill flattens the fold between the two triangles only, Liepa also weighs the seam)
            int found = 0;
            for (int seed = 1; seed <= 40 && found < 2; ++seed) {
                DMesh3 m = NoisyPlane(7, seed);
                int t0 = m.TriangleIndices().OrderBy(t => m.GetTriCentroid(t).Distance(new Vector3d(3.3, 3.6, 0))).First();
                m.RemoveTriangle(t0, true, false);
                m.RemoveTriangle(m.TriangleIndices().OrderBy(t => m.GetTriCentroid(t).Distance(new Vector3d(3.3, 3.6, 0))).First(), true, false);
                EdgeLoop hole = new MeshBoundaryLoops(m).Loops.OrderBy(l => l.VertexCount).First();
                if (hole.VertexCount != 4) continue;

                DMesh3 direct = new DMesh3(m);
                var f = new LiepaHoleFill(direct, new MeshBoundaryLoops(direct).Loops.OrderBy(l => l.VertexCount).First());
                if (f.Apply() == false) continue;
                var expected = new HashSet<string>(f.FillTriangles.Select(t => PositionKey(direct, t)));

                HashSet<string> Repaired(MeshAutoRepair.HoleFillModes mode) {
                    var rep = new MeshAutoRepair(new DMesh3(m)) { HoleFillMode = mode };
                    Assert.True(rep.Apply());
                    return new HashSet<string>(rep.Mesh.TriangleIndices().Select(t => PositionKey(rep.Mesh, t)));
                }
                if (expected.IsSubsetOf(Repaired(MeshAutoRepair.HoleFillModes.Minimal)))
                    continue;       // both fills pick the same diagonal here
                Assert.Subset(Repaired(MeshAutoRepair.HoleFillModes.Liepa), expected);
                found++;
            }
            Assert.Equal(2, found);
        }

        [Fact]
        public void Reuse_NothingLeaksBetweenRuns()
        {
            DMesh3 m1 = BuildSmall("sphere-a");
            EdgeLoop l1 = SmallestLoop(m1);
            DMesh3 m2 = BuildSmall("plane-a");
            EdgeLoop l2 = SmallestLoop(m2);

            // reference fresh runs
            DMesh3 ref1 = new DMesh3(m1);
            var fRef1 = new LiepaHoleFill(ref1, SmallestLoop(ref1));
            Assert.True(fRef1.Apply(), fRef1.FailureReason);
            DMesh3 ref2 = new DMesh3(m2);
            var fRef2 = new LiepaHoleFill(ref2, SmallestLoop(ref2));
            Assert.True(fRef2.Apply(), fRef2.FailureReason);

            // reused instance: fail (limit) -> succeed (m1) -> fail (already filled) -> succeed (m2)
            var reused = new LiepaHoleFill(m1, l1) { MaxLoopVertices = 2 };
            Assert.False(reused.Apply());
            Assert.NotEqual("", reused.FailureReason);
            Assert.Empty(reused.FillTriangles);
            Assert.True(double.IsNaN(reused.MaxDihedralAngle));

            reused.MaxLoopVertices = 500;
            Assert.True(reused.Apply(), reused.FailureReason);
            Assert.Equal("", reused.FailureReason);
            Assert.Equal(fRef1.MaxDihedralAngle, reused.MaxDihedralAngle);
            Assert.Equal(
                fRef1.FillTriangles.Select(t => ref1.GetTriangle(t)).ToArray(),
                reused.FillTriangles.Select(t => m1.GetTriangle(t)).ToArray());

            // re-running on the now-filled loop fails cleanly and clears outputs
            Assert.False(reused.Apply());
            Assert.NotEqual("", reused.FailureReason);
            Assert.Empty(reused.FillTriangles);
            Assert.Empty(reused.FillVertices);
            Assert.True(double.IsNaN(reused.MaxDihedralAngle));

            // second distinct mesh on the same instance matches a fresh run bit for bit
            reused.Mesh = m2;
            reused.FillLoop = l2;
            Assert.True(reused.Apply(), reused.FailureReason);
            Assert.Equal("", reused.FailureReason);
            Assert.Equal(fRef2.MaxDihedralAngle, reused.MaxDihedralAngle);
            Assert.Equal(
                fRef2.FillTriangles.Select(t => ref2.GetTriangle(t)).ToArray(),
                reused.FillTriangles.Select(t => m2.GetTriangle(t)).ToArray());
        }

        [Theory]
        [InlineData(-200)]
        [InlineData(-100)]
        [InlineData(100)]
        [InlineData(200)]
        public void ExtremePowerOfTwoScales_MatchOriginalBitForBit(int exponent)
        {
            double scale = Math.Pow(2.0, exponent);
            DMesh3 m0 = BuildSmall("sphere-a");
            DMesh3 m1 = new DMesh3(m0);
            foreach (int v in m1.VertexIndices())
                m1.SetVertex(v, m1.GetVertex(v) * scale);

            var f0 = new LiepaHoleFill(m0, SmallestLoop(m0)) { CheckFill = false };
            var f1 = new LiepaHoleFill(m1, SmallestLoop(m1)) { CheckFill = false };
            Assert.True(f0.Apply(), f0.FailureReason);
            Assert.True(f1.Apply(), f1.FailureReason);
            Assert.Equal(f0.MaxDihedralAngle, f1.MaxDihedralAngle);
            Assert.Equal(
                f0.FillTriangles.Select(t => m0.GetTriangle(t)).ToArray(),
                f1.FillTriangles.Select(t => m1.GetTriangle(t)).ToArray());
        }

        [Fact]
        public void NonFiniteAndNullInputs_FailCleanlyWithoutChangingTheMesh()
        {
            Assert.False(new LiepaHoleFill(null, null).Apply());
            DMesh3 m = BuildSmall("sphere-a");
            Assert.False(new LiepaHoleFill(m, null).Apply());

            // non-finite loop vertex: refused, mesh unchanged
            foreach (double bad in new[] { double.NaN, double.PositiveInfinity, double.NegativeInfinity }) {
                DMesh3 mb = new DMesh3(m);
                EdgeLoop loop = SmallestLoop(mb);
                mb.SetVertex(loop.Vertices[0], new Vector3d(bad, 0, 0));
                int trisBefore = mb.TriangleCount;
                var fill = new LiepaHoleFill(mb, loop);
                Assert.False(fill.Apply());
                Assert.Contains("not finite", fill.FailureReason);
                Assert.Empty(fill.FillTriangles);
                Assert.True(double.IsNaN(fill.MaxDihedralAngle));
                Assert.Equal(trisBefore, mb.TriangleCount);
            }
        }

        static string PositionKey(DMesh3 m, int t)
        {
            Index3i tri = m.GetTriangle(t);
            var p = new[] { m.GetVertex(tri.a), m.GetVertex(tri.b), m.GetVertex(tri.c) }
                .Select(v => $"{v.x:R},{v.y:R},{v.z:R}").OrderBy(s => s, StringComparer.Ordinal);
            return string.Join(";", p);
        }
    }
}
