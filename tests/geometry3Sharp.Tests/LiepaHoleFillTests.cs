using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// LiepaHoleFill: Liepa 2003 O(n^3) dihedral-and-area dynamic programme, checked against a brute-force enumeration of all
    /// triangulations on small loops; validity, orientation, extreme scales, failure paths, reuse, invariance, determinism,
    /// and MeshAutoRepair Liepa mode (including fallback).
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

            int loopsBefore = new MeshBoundaryLoops(m).Count;
            // from every start vertex: the closing loop edge (V[n-1], V[0]) of the programme is each loop edge once
            for (int r = 0; r < n; ++r) {
                DMesh3 mr = new DMesh3(m);
                int[] rotated = Enumerable.Range(0, n).Select(k => V[(k + r) % n]).ToArray();
                var fill = new LiepaHoleFill(mr, EdgeLoop.FromVertices(mr, rotated, false));
                Assert.True(fill.Apply(), fill.FailureReason);
                Assert.Equal(n - 2, fill.FillTriangles.Length);

                var mine = fill.FillTriangles.Select(t => mr.GetTriangle(t))
                    .Select(t => new Index3i(local[t.a], local[t.b], local[t.c])).ToList();
                var w = Weight(mr, V, mine);
                Assert.True(Math.Abs(w.angle - bestAngle) <= 1e-7, $"{name} start {r}: max dihedral {w.angle} vs optimum {bestAngle}");
                Assert.True(w.area <= bestArea * (1 + 1e-7), $"{name} start {r}: area {w.area} vs optimum {bestArea}");
                Assert.True(Math.Abs(fill.MaxDihedralAngle - w.angle) <= 1e-7, $"{name} start {r}: reported {fill.MaxDihedralAngle} vs {w.angle}");

                Assert.True(mr.CheckValidity(false, FailMode.ReturnOnly));
                Assert.Equal(loopsBefore - 1, new MeshBoundaryLoops(mr).Count);
                if (loopsBefore == 1) Assert.True(mr.IsClosed());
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

            // (the existing chord lies in the hole's plane across the hole, so any fill covers it: the exact check, whose open box test
            // used to skip such flat triangles, now refuses this hole; the chord rule itself is tested on the unchecked DP, #2657)
            var refused = new LiepaHoleFill(new DMesh3(m), InnerLoop(new DMesh3(m)));
            Assert.False(refused.Apply());
            Assert.Contains("intersects", refused.FailureReason);
            var fill = new LiepaHoleFill(m, loop) { CheckFill = false, AvoidMeshIntersections = false };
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
            Assert.True(new LiepaHoleFill(m, InnerLoop(m)) { CheckFill = false, AvoidMeshIntersections = false }.Apply());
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
                // canonicalize each triangle by cyclic rotation only (preserves winding orientation)
                string OrientedKey(DMesh3 m, int[] tris) => string.Join(";", tris.Select(t => m.GetTriangle(t)).Select(t => {
                    if (t.a <= t.b && t.a <= t.c) return $"{t.a},{t.b},{t.c}";
                    if (t.b <= t.a && t.b <= t.c) return $"{t.b},{t.c},{t.a}";
                    return $"{t.c},{t.a},{t.b}";
                }).OrderBy(x => x, StringComparer.Ordinal));
                if (s.IsExact || !ties)
                    Assert.Equal(OrientedKey(m0, f0.FillTriangles), OrientedKey(m1, f1.FillTriangles));
                if (s.IsExact)
                    Assert.Equal(f0.MaxDihedralAngle, f1.MaxDihedralAngle);
                else
                    Assert.True(Math.Abs(f0.MaxDihedralAngle - f1.MaxDihedralAngle) <= 1e-9 + 64 * s.Resolution(2),
                        $"{name} {frame}: {f0.MaxDihedralAngle} vs {f1.MaxDihedralAngle}");
                Assert.Equal(f0.FillTriangles.Length, f1.FillTriangles.Length);
                Assert.True(m1.CheckValidity(false, FailMode.ReturnOnly));
                if (m0.IsClosed()) Assert.True(m1.IsClosed());
                Assert.Equal(0, MeshRepairMetrics.SelfIntersections(m1));
                Assert.True(Invariance.AllFinite(m1));
            }
        }

        [Fact]
        public void Deterministic_RepeatedRunsGiveTheSameFill()
        {
            (DMesh3 mesh, double ang) Run() {
                DMesh3 m = Hole(Sphere(24), new Vector3d(0.2, -0.3, 0.93).Normalized, 0.6);
                var f = new LiepaHoleFill(m, SmallestLoop(m));
                Assert.True(f.Apply(), f.FailureReason);
                return (m, f.MaxDihedralAngle);
            }
            var a = Run();
            var b = Run();
            Assert.Equal("", Invariance.Difference(a.mesh, b.mesh));
            Assert.Equal(a.ang, b.ang);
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

        [Theory]
        [InlineData(4)]
        [InlineData(8)]
        public void MeshAutoRepair_LiepaMode_FallsBackToMinimalWhenLiepaRefuses(int k)
        {
            // Annulus with a closed tetrahedron poking through the hole (survives remove_loners): Liepa refuses
            // (intersection), and MeshAutoRepair must fall back to MinimalHoleFill (kills M19 for k=8, M20 for k=4),
            // NOT SimpleHoleFiller (which adds an interior centroid vertex).
            DMesh3 m = Annulus(k);
            int p0 = m.AppendVertex(new Vector3d(-0.2, -0.2, -0.5));
            int p1 = m.AppendVertex(new Vector3d(0.2, -0.2, -0.5));
            int p2 = m.AppendVertex(new Vector3d(0.0, 0.2, -0.5));
            int p3 = m.AppendVertex(new Vector3d(0.0, 0.0, 1.0));
            m.AppendTriangle(p0, p2, p1);
            m.AppendTriangle(p0, p1, p3);
            m.AppendTriangle(p1, p2, p3);
            m.AppendTriangle(p2, p0, p3);
            EdgeLoop inner = InnerLoop(m);
            Assert.Equal(k, inner.VertexCount);
            Assert.False(new LiepaHoleFill(new DMesh3(m), InnerLoop(new DMesh3(m))).Apply());

            // Reference MinimalHoleFill triangulation of the inner hole
            DMesh3 minRef = new DMesh3(m);
            var mf = new MinimalHoleFill(minRef, InnerLoop(minRef)) { CheckFill = false };   // (this scene has no clean fill: the unchecked one is the reference)
            Assert.True(mf.Apply());
            var expectedMinimal = new HashSet<string>(mf.FillTriangles.Select(t => PositionKey(minRef, t)));
            Assert.Equal(k - 2, expectedMinimal.Count);

            var repair = new MeshAutoRepair(new DMesh3(m)) { HoleFillMode = MeshAutoRepair.HoleFillModes.Liepa, RemoveMode = MeshAutoRepair.RemoveModes.None };
            Assert.True(repair.Apply());
            DMesh3 r = repair.Mesh;
            Assert.True(r.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(Invariance.AllFinite(r));
            // MinimalHoleFill adds no interior vertices (SimpleHoleFiller adds a center vertex per loop)
            Assert.Equal(m.VertexCount, r.VertexCount);
            var got = new HashSet<string>(r.TriangleIndices().Select(t => PositionKey(r, t)));
            Assert.True(expectedMinimal.IsSubsetOf(got), "expected MinimalHoleFill fallback triangles for k=" + k);
        }

        [Fact]
        public void TiltedRegularPolygon_PrefersWellShapedTriangulation()
        {
            // Kills M14 (AngleTolerance = 0):
            // 1) In a tilted plane, coplanar triangles of a regular 12-gon still get a well-shaped fill.
            // 2) On a nearly-planar elongated rhombus with a ~2e-10 rad crease (well below AngleTolerance = 1e-9),
            //    the skinny long diagonal has a ~6e-12 rad smaller max dihedral than the well-shaped short diagonal;
            //    AngleTolerance must treat them as tied so the shape tie-breaker picks the short diagonal.
            double WorstShape(DMesh3 mesh, int[] tris) {
                double worst = 0;
                foreach (int t in tris) {
                    Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                    mesh.GetTriVertices(t, ref a, ref b, ref c);
                    double e2 = Math.Max(a.DistanceSquared(b), Math.Max(b.DistanceSquared(c), c.DistanceSquared(a)));
                    double area = 0.5 * (b - a).Cross(c - a).Length;
                    worst = Math.Max(worst, e2 / area);
                }
                return worst;
            }
            DMesh3 flat = Annulus(12);
            var fFlat = new LiepaHoleFill(flat, InnerLoop(flat));
            Assert.True(fFlat.Apply(), fFlat.FailureReason);
            double flatShape = WorstShape(flat, fFlat.FillTriangles);

            DMesh3 tilted = Annulus(12);
            MeshTransforms.Rotate(tilted, Vector3d.Zero, Quaterniond.AxisAngleD(new Vector3d(1, 2, 3).Normalized, 37.0));
            var fTilted = new LiepaHoleFill(tilted, InnerLoop(tilted));
            Assert.True(fTilted.Apply(), fTilted.FailureReason);
            Assert.Equal(10, fTilted.FillTriangles.Length);
            double tiltedShape = WorstShape(tilted, fTilted.FillTriangles);
            Assert.True(tiltedShape <= flatShape * 1.001, $"tilted regular 12-gon picked worse shape: {tiltedShape:F3} vs flat {flatShape:F3}");

            // Nearly-planar rhombus hole: CW inner loop v0=(-4,0,0), v1=(0,1,eps), v2=(4,0,0), v3=(0,-1,eps)
            // with collar triangles tilted by ~2*eps so long diagonal has max dihedral 2*eps (shape 16.0)
            // while short diagonal has max dihedral ~2.0616*eps (shape 4.25); diff ~6.16e-12 << AngleTolerance.
            double eps = 1e-10;
            var rh = new DMesh3();
            int v0 = rh.AppendVertex(new Vector3d(-4, 0, 0));
            int v1 = rh.AppendVertex(new Vector3d(0, 1, eps));
            int v2 = rh.AppendVertex(new Vector3d(4, 0, 0));
            int v3 = rh.AppendVertex(new Vector3d(0, -1, eps));
            int c01 = rh.AppendVertex(new Vector3d(-4, 2, 4 * eps));
            int c12 = rh.AppendVertex(new Vector3d(4, 2, 4 * eps));
            int c23 = rh.AppendVertex(new Vector3d(4, -2, 4 * eps));
            int c30 = rh.AppendVertex(new Vector3d(-4, -2, 4 * eps));
            // collar triangles around the hole (outward +z normals, sharing no vertices between opposite sides)
            rh.AppendTriangle(v0, v1, c01);
            rh.AppendTriangle(v1, v2, c12);
            rh.AppendTriangle(v2, v3, c23);
            rh.AppendTriangle(v3, v0, c30);
            rh.AppendTriangle(v1, c12, c01);
            rh.AppendTriangle(v2, c23, c12);
            rh.AppendTriangle(v3, c30, c23);
            rh.AppendTriangle(v0, c01, c30);
            EdgeLoop rhLoop = InnerLoop(rh);
            Assert.Equal(4, rhLoop.VertexCount);
            var fRh = new LiepaHoleFill(rh, rhLoop);
            Assert.True(fRh.Apply(), fRh.FailureReason);
            Assert.Equal(2, fRh.FillTriangles.Length);
            double rhShape = WorstShape(rh, fRh.FillTriangles);
            Assert.True(rhShape < 5.0, $"expected well-shaped short diagonal (~4.25), got worst shape {rhShape:F3}");
        }

        // these tests assert on wall time: they run while no other test runs (WallClockCollection). The class inside has the
        // name of the outer one, so the name filters of the checks (`+LiepaHoleFillTests.`) still select them
        public class WallClock
        {
            [Collection(geometry3Sharp.Tests.WallClockCollection.Name)]
            public class LiepaHoleFillTests
            {
                [Fact]
                public void LargeLoopNearMaxLoopVertices_FillsWithinTimeBound()
                {
                    // Class 10 performance bound near MaxLoopVertices (240 vertices -> 238 triangles)
                    DMesh3 m = Annulus(240);
                    EdgeLoop loop = InnerLoop(m);
                    Assert.Equal(240, loop.VertexCount);
                    var sw = System.Diagnostics.Stopwatch.StartNew();
                    var fill = new LiepaHoleFill(m, loop);
                    Assert.True(fill.Apply(), fill.FailureReason);
                    sw.Stop();
                    Assert.Equal(238, fill.FillTriangles.Length);
                    Assert.True(m.CheckValidity(false, FailMode.ReturnOnly));
                    Assert.True(Invariance.AllFinite(m));
                    Assert.True(sw.ElapsedMilliseconds < 10000, $"240-vertex loop took {sw.ElapsedMilliseconds} ms");
                }
            }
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

            // default CheckFill = true must work at extreme scales too
            var f0 = new LiepaHoleFill(m0, SmallestLoop(m0));
            var f1 = new LiepaHoleFill(m1, SmallestLoop(m1));
            Assert.True(f0.Apply(), f0.FailureReason);
            Assert.True(f1.Apply(), f1.FailureReason);
            Assert.Equal(f0.MaxDihedralAngle, f1.MaxDihedralAngle);
            Assert.Equal(
                f0.FillTriangles.Select(t => m0.GetTriangle(t)).ToArray(),
                f1.FillTriangles.Select(t => m1.GetTriangle(t)).ToArray());
            Assert.True(m1.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(m1.IsClosed());
        }

        [Theory]
        [InlineData(0)]
        [InlineData(-200)]
        [InlineData(-100)]
        [InlineData(100)]
        [InlineData(200)]
        public void PureSeamFold_IsRefusedAtAllScales(int exponent)
        {
            // a single triangle: filling its 3-edge boundary adds the opposite face folded 180 degrees over every seam
            // (no self-intersection outside shared edges, pure seam-fold rejection by CheckFill)
            double scale = Math.Pow(2.0, exponent);
            var m = new DMesh3();
            int a = m.AppendVertex(new Vector3d(0, 0, 0) * scale);
            int b = m.AppendVertex(new Vector3d(1, 0, 0) * scale);
            int c = m.AppendVertex(new Vector3d(0, 1, 0) * scale);
            m.AppendTriangle(a, b, c);
            EdgeLoop loop = new MeshBoundaryLoops(m).Loops[0];

            var fill = new LiepaHoleFill(m, loop);
            Assert.False(fill.Apply());
            Assert.Contains("folds", fill.FailureReason);
            Assert.Empty(fill.FillTriangles);
            Assert.True(double.IsNaN(fill.MaxDihedralAngle));
            Assert.Equal(1, m.TriangleCount);
        }

        [Fact]
        public void ReversedAndInconsistentLoops_AreRefusedWithoutChangingMesh()
        {
            // 1. Reversed loop on a large sphere cap (seam dihedral ~40 deg, so inverted seam is ~140 deg < 170 deg):
            // without orientation validation, FillIsSound would pass and CheckValidity would fail.
            DMesh3 cap = Hole(Sphere(16), Vector3d.AxisZ, 0.7);
            EdgeLoop fwd = SmallestLoop(cap);
            int[] revVerts = Enumerable.Reverse(fwd.Vertices).ToArray();
            EdgeLoop rev = EdgeLoop.FromVertices(cap, revVerts, false);
            int trisBefore = cap.TriangleCount;
            var fCap = new LiepaHoleFill(cap, rev);
            Assert.False(fCap.Apply());
            Assert.Contains("orientation", fCap.FailureReason);
            Assert.Equal(trisBefore, cap.TriangleCount);
            Assert.True(cap.CheckValidity(false, FailMode.ReturnOnly));

            // 2. Reversed flat loop even with CheckFill = false
            DMesh3 flat = Annulus(6);
            EdgeLoop flatRev = EdgeLoop.FromVertices(flat, Enumerable.Reverse(InnerLoop(flat).Vertices).ToArray(), false);
            var fFlat = new LiepaHoleFill(flat, flatRev) { CheckFill = false };
            Assert.False(fFlat.Apply());
            Assert.Contains("orientation", fFlat.FailureReason);

            // 3. Inconsistently oriented loop (one adjacent triangle flipped): must be refused
            DMesh3 inc = Annulus(4);
            int[] iv = InnerLoop(inc).Vertices.ToArray();
            int e0 = inc.FindEdge(iv[0], iv[1]);
            int t0 = inc.GetEdgeT(e0).a;
            Index3i tri0 = inc.GetTriangle(t0);
            inc.RemoveTriangle(t0, false, false);
            inc.AppendTriangle(tri0.a, tri0.c, tri0.b);
            var fInc = new LiepaHoleFill(inc, EdgeLoop.FromVertices(inc, iv, false)) { CheckFill = false };
            Assert.False(fInc.Apply());
            Assert.Contains("orientation", fInc.FailureReason);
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

        [Fact]
        public void DegenerateInvalidAndNonConvexLoops_HandledCleanly()
        {
            // 1. Valid n == 3 hole (one triangle removed from sphere)
            DMesh3 s3 = Sphere(8);
            s3.RemoveTriangle(s3.TriangleIndices().First(), true, false);
            EdgeLoop l3 = SmallestLoop(s3);
            Assert.Equal(3, l3.VertexCount);
            var f3 = new LiepaHoleFill(s3, l3);
            Assert.True(f3.Apply(), f3.FailureReason);
            Assert.Single(f3.FillTriangles);
            Assert.True(s3.IsClosed() && s3.CheckValidity(false, FailMode.ReturnOnly));

            // 2. Fewer than 3 vertices, repeated vertex, invalid vertex id, non-boundary edge
            DMesh3 a6 = Annulus(6);
            int[] v6 = InnerLoop(a6).Vertices;
            Assert.False(new LiepaHoleFill(a6, new EdgeLoop(a6, new[] { v6[0], v6[1] }, new int[0], false)).Apply());
            Assert.False(new LiepaHoleFill(a6, new EdgeLoop(a6, new[] { v6[0], v6[1], v6[0], v6[2] }, new int[0], false)).Apply());
            Assert.False(new LiepaHoleFill(a6, new EdgeLoop(a6, new[] { v6[0], v6[1], 999999 }, new int[0], false)).Apply());
            Assert.False(new LiepaHoleFill(a6, new EdgeLoop(a6, new[] { v6[0], v6[2], v6[4] }, new int[0], false)).Apply());

            // 3. All-coincident loop vertices -> degenerate loop
            DMesh3 coinc = Annulus(4);
            EdgeLoop lCoinc = InnerLoop(coinc);
            foreach (int v in lCoinc.Vertices) coinc.SetVertex(v, new Vector3d(1, 2, 3));
            var fCoinc = new LiepaHoleFill(coinc, lCoinc);
            Assert.False(fCoinc.Apply());
            Assert.Contains("degenerate", fCoinc.FailureReason);

            // 4. Overflowing loop extent (+/- 1e308)
            DMesh3 ovf = Annulus(4);
            EdgeLoop lOvf = InnerLoop(ovf);
            ovf.SetVertex(lOvf.Vertices[0], new Vector3d(-1e308, 0, 0));
            ovf.SetVertex(lOvf.Vertices[1], new Vector3d(1e308, 0, 0));
            var fOvf = new LiepaHoleFill(ovf, lOvf);
            Assert.False(fOvf.Apply());
            Assert.Contains("overflow", fOvf.FailureReason);

            // 5. All-collinear slit -> no valid triangulation
            DMesh3 slit = Annulus(4);
            EdgeLoop lSlit = InnerLoop(slit);
            for (int i = 0; i < 4; ++i) slit.SetVertex(lSlit.Vertices[i], new Vector3d(i, 0, 0));
            var fSlit = new LiepaHoleFill(slit, lSlit);
            Assert.False(fSlit.Apply());
            Assert.Contains("no valid triangulation", fSlit.FailureReason);

            // 6. Non-convex planar hole (L-shape cut from a flat grid): outward normals, no self-intersections
            DMesh3 grid = NoisyPlane(7, 1);
            foreach (int v in grid.VertexIndices()) { Vector3d p = grid.GetVertex(v); grid.SetVertex(v, new Vector3d(p.x, p.y, 0)); }
            // remove an L-shaped block of 3 grid squares: (2,2), (3,2), (2,3)
            foreach (int t in grid.TriangleIndices().ToList()) {
                Vector3d c = grid.GetTriCentroid(t);
                bool inL = (c.x > 2 && c.x < 4 && c.y > 2 && c.y < 3) || (c.x > 2 && c.x < 3 && c.y > 3 && c.y < 4);
                if (inL) grid.RemoveTriangle(t, true, false);
            }
            EdgeLoop lShape = SmallestLoop(grid);
            Assert.Equal(8, lShape.VertexCount);
            var fL = new LiepaHoleFill(grid, lShape);
            Assert.True(fL.Apply(), fL.FailureReason);
            Assert.Equal(6, fL.FillTriangles.Length);
            Assert.True(fL.MaxDihedralAngle < 1e-9);
            foreach (int t in fL.FillTriangles)
                Assert.True(Math.Abs(grid.GetTriNormal(t).z - 1) < 1e-12);
            Assert.Equal(0, MeshRepairMetrics.SelfIntersections(grid));
            Assert.True(grid.CheckValidity(false, FailMode.ReturnOnly));

            // 7. Mesh with triangle groups enabled: rollback leaves existing groups and triangles intact
            DMesh3 grouped = Annulus(8);
            grouped.EnableTriangleGroups(7);
            grouped.AppendTriangle(
                grouped.AppendVertex(new Vector3d(-0.5, -0.5, -0.5)),
                grouped.AppendVertex(new Vector3d(0.5, 0.5, -0.5)),
                grouped.AppendVertex(new Vector3d(0, 0, 1)), 9);
            var gBefore = grouped.TriangleIndices().ToDictionary(t => t, t => (grouped.GetTriangle(t), grouped.GetTriangleGroup(t)));
            var fGrp = new LiepaHoleFill(grouped, InnerLoop(grouped));
            Assert.False(fGrp.Apply());
            Assert.Equal(gBefore.Count, grouped.TriangleCount);
            foreach (var kv in gBefore) {
                Assert.True(grouped.IsTriangle(kv.Key));
                Assert.Equal(kv.Value.Item1, grouped.GetTriangle(kv.Key));
                Assert.Equal(kv.Value.Item2, grouped.GetTriangleGroup(kv.Key));
            }
            Assert.True(grouped.CheckValidity(false, FailMode.ReturnOnly));

            // 8. Adjacent triangle with non-finite off-loop vertex: does not throw or corrupt loop fill
            DMesh3 adjBad = Annulus(6);
            EdgeLoop lAdj = InnerLoop(adjBad);
            int offLoop = adjBad.VertexIndices().First(v => !lAdj.Vertices.Contains(v));
            adjBad.SetVertex(offLoop, new Vector3d(double.NaN, 0, 0));
            var fAdj = new LiepaHoleFill(adjBad, lAdj);
            Assert.True(fAdj.Apply(), fAdj.FailureReason);
            Assert.Equal(4, fAdj.FillTriangles.Length);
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
