using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// MeshSweepCollision (docs/internal/design/CCD.md 10.14, 10.15): start positions that overlap (#3527) against an exact test of
    /// every triangle pair, parts inside a solid, and the search in the order of time (#3528) against all pairs.
    /// </summary>
    public class MeshSweepCollisionOrderTests
    {
        static Vector3d V(double x, double y, double z) => new Vector3d(x, y, z);

        static DMesh3 box(Vector3d center, double size, Matrix3d? r = null)
        {
            DMesh3 m = new TrivialBox3Generator() { Box = new Box3d(Vector3d.Zero, size * 0.5 * Vector3d.One) }.Generate().MakeDMesh();
            return map(m, x => (r.HasValue ? r.Value * x : x) + center);
        }

        static DMesh3 sphere(Vector3d center, double radius, int edgeVertices)
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube() { Radius = radius, EdgeVertices = edgeVertices }.Generate().MakeDMesh();
            MeshTransforms.Translate(m, center);
            return m;
        }

        static Vector3d[] moved(DMesh3 m, Func<Vector3d, Vector3d> f)
        {
            var e = new Vector3d[m.MaxVertexID];
            foreach (int vid in m.VertexIndices()) e[vid] = f(m.GetVertex(vid));
            return e;
        }

        static DMesh3 map(DMesh3 m, Func<Vector3d, Vector3d> f)
        {
            var c = new DMesh3(m);
            foreach (int vid in c.VertexIndices()) c.SetVertex(vid, f(c.GetVertex(vid)));
            return c;
        }

        static DMesh3 triangle(Vector3d p0, Vector3d p1, Vector3d p2)
        {
            var m = new DMesh3();
            m.AppendTriangle(m.AppendVertex(p0), m.AppendVertex(p1), m.AppendVertex(p2));
            return m;
        }

        // both meshes in one, for a self sweep; the end positions one after the other
        static DMesh3 joined(DMesh3 a, Vector3d[] ea, DMesh3 b, Vector3d[] eb, out Vector3d[] end)
        {
            var m = new DMesh3(a, true);
            int[] mapV;
            new MeshEditor(m).AppendMesh(b, out mapV);
            end = new Vector3d[m.MaxVertexID];
            foreach (int v in a.VertexIndices()) end[v] = ea[v];
            foreach (int v in b.VertexIndices()) end[mapV[v]] = eb[v];
            return m;
        }

        // ---- an independent exact test of the start position: integers, closed triangles, no code of the library

        static BigInteger[] exact(Vector3d p)
        {
            var r = new BigInteger[3];
            for (int c = 0; c < 3; ++c) {
                // (coordinates that are multiples of 2^-80, below 2^200)
                double x = p[c];
                long bits = BitConverter.DoubleToInt64Bits(x);
                int e = (int)((bits >> 52) & 0x7FF) - 1075;
                if (x == 0) { r[c] = 0; continue; }
                BigInteger m = (bits & 0xFFFFFFFFFFFFFL) | (1L << 52);
                int shift = e + 80;
                if (shift < 0) {
                    Assert.True((m & ((BigInteger.One << -shift) - 1)).IsZero, "coordinate below the grid");
                    m >>= -shift;
                } else
                    m <<= shift;
                r[c] = x < 0 ? -m : m;
            }
            return r;
        }

        static BigInteger[] minus(BigInteger[] a, BigInteger[] b) => new[] { a[0] - b[0], a[1] - b[1], a[2] - b[2] };
        static BigInteger[] cross(BigInteger[] a, BigInteger[] b) => new[] { a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0] };
        static BigInteger dot(BigInteger[] a, BigInteger[] b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
        static int side(BigInteger[] a, BigInteger[] b, BigInteger[] c, BigInteger[] d) => dot(cross(minus(b, a), minus(c, a)), minus(d, a)).Sign;

        // the closed segment and the closed triangle have a common point
        static bool segment_hits(BigInteger[] p, BigInteger[] q, BigInteger[] a, BigInteger[] b, BigInteger[] c)
        {
            int sp = side(a, b, c, p), sq = side(a, b, c, q);
            if (sp * sq > 0) return false;
            if (sp != 0 || sq != 0) {
                int s0 = side(p, q, a, b), s1 = side(p, q, b, c), s2 = side(p, q, c, a);
                return (s0 >= 0 && s1 >= 0 && s2 >= 0) || (s0 <= 0 && s1 <= 0 && s2 <= 0);
            }
            // in one plane: dropped to two coordinates
            BigInteger[] n = cross(minus(b, a), minus(c, a));
            int k = n[0].IsZero == false ? 0 : n[1].IsZero == false ? 1 : 2, i = (k + 1) % 3, j = (k + 2) % 3;
            int turn(BigInteger[] x, BigInteger[] y, BigInteger[] z) => ((y[i] - x[i]) * (z[j] - x[j]) - (y[j] - x[j]) * (z[i] - x[i])).Sign;
            bool within(BigInteger[] x, BigInteger[] y, BigInteger[] z)     // z on the line of x and y: between them
                => (x[i] - z[i]) * (y[i] - z[i]) <= 0 && (x[j] - z[j]) * (y[j] - z[j]) <= 0;
            bool cross2(BigInteger[] x, BigInteger[] y)
            {
                int t0 = turn(p, q, x), t1 = turn(p, q, y), t2 = turn(x, y, p), t3 = turn(x, y, q);
                if (t0 * t1 < 0 && t2 * t3 < 0) return true;
                return (t0 == 0 && within(p, q, x)) || (t1 == 0 && within(p, q, y)) || (t2 == 0 && within(x, y, p)) || (t3 == 0 && within(x, y, q));
            }
            if (cross2(a, b) || cross2(b, c) || cross2(c, a)) return true;
            int r0 = turn(a, b, p), r1 = turn(b, c, p), r2 = turn(c, a, p);
            return (r0 > 0 && r1 > 0 && r2 > 0) || (r0 < 0 && r1 < 0 && r2 < 0);
        }

        // some triangle of a and some triangle of b have a common point
        static bool surfaces_meet(DMesh3 a, DMesh3 b)
        {
            BigInteger[][] pa = Enumerable.Range(0, a.MaxVertexID).Select(v => a.IsVertex(v) ? exact(a.GetVertex(v)) : null).ToArray();
            BigInteger[][] pb = Enumerable.Range(0, b.MaxVertexID).Select(v => b.IsVertex(v) ? exact(b.GetVertex(v)) : null).ToArray();
            bool any(DMesh3 e, BigInteger[][] pe, DMesh3 t, BigInteger[][] pt)
            {
                foreach (int eid in e.EdgeIndices())
                    foreach (int tid in t.TriangleIndices()) {
                        Index2i ev = e.GetEdgeV(eid);
                        Index3i tv = t.GetTriangle(tid);
                        if (segment_hits(pe[ev.a], pe[ev.b], pt[tv.a], pt[tv.b], pt[tv.c])) return true;
                    }
                return false;
            }
            return any(a, pa, b, pb) || any(b, pb, a, pa);
        }

        // ---- the start position

        // #3527: two triangles that cross from the start (an edge of one through the other's inside, no contact of a vertex and a
        // triangle or of two edges): a collision at time 0, whether they move or not, in every mode
        [Fact]
        public void CrossingAtTheStart_IsACollisionAtZero()
        {
            DMesh3 a = triangle(V(-4, -4, 0), V(4, -4, 0), V(0, 4, 0)), b = triangle(V(0, 0, -1), V(0.25, 0, 3), V(-0.25, 0.125, 3));
            foreach (Vector3d move in new[] { Vector3d.Zero, V(0.25, 0, 0), V(0, 0, 100) })
                foreach (bool all in new[] { false, true })
                    foreach (bool certify in new[] { false, true })
                        foreach (int mode in new[] { 0, 1, 2 }) {
                            Vector3d[] ea = moved(a, x => x), eb = moved(b, x => x + move), end;
                            DMesh3 both = joined(a, ea, b, eb, out end);
                            MeshSweepCollision s = mode == 0 ? new MeshSweepCollision(a, ea, b, eb) : mode == 1 ? new MeshSweepCollision(b, eb, a, ea) : new MeshSweepCollision(both, end);
                            s.CollectAll = all; s.ExactCertification = certify;
                            string at = $"move {move} all {all} exact {certify} mode {mode}";
                            for (int run = 0; run < 2; ++run) {      // (reuse)
                                Assert.True(s.Compute() == MeshSweepStatus.Collision, at);
                                Assert.True(s.EarliestTimeOfImpact == 0 && s.EarliestNearContactTime == 0, at);
                                Assert.Equal(certify, s.ExactEarliestTimeOfImpact.HasValue);
                                if (certify) Assert.Equal(0, s.ExactEarliestTimeOfImpact.CompareTo(ExactCcdTime.Zero));
                                var through = s.Contacts.Where(c => c.Kind == SweepContactKind.EdgeTriangle).ToList();
                                Assert.Equal(2, through.Count);       // (two edges of b leave the triangle a)
                                foreach (SweepContact c in through) {
                                    Assert.Equal(mode != 0, c.FirstOfMeshA);
                                    Assert.Equal((CcdStatus.Collision, 0.0, 0.0), (c.Result.Status, c.Result.TimeOfImpact, c.Result.NearContactTime));
                                    DMesh3 m = mode == 2 ? both : b;
                                    Index2i e = m.GetEdgeV(c.First);
                                    Assert.True(m.GetVertex(e.a).z * m.GetVertex(e.b).z < 0);
                                    Assert.Equal(0, c.Second);
                                }
                                if (all == false) Assert.Equal(2, s.Contacts.Count);
                            }
                        }
        }

        // a crossing start is proved without the solver: other pairs at their iteration limit do not make it IterationLimit
        [Fact]
        public void CrossingAtTheStart_WithPairsAtTheIterationLimit_IsACollision()
        {
            DMesh3 a = sphere(Vector3d.Zero, 1, 4), b = sphere(V(0.9, 0.3, 0.2), 1, 4);
            Vector3d[] ea = moved(a, x => x + V(0.5, 0.1, 0)), eb = moved(b, x => x);
            var o = new CcdOptions { MaxIterations = 1 };
            Assert.Contains(from_all_pairs(a, ea, b, eb, o).contacts, c => c.Result.Status == CcdStatus.IterationLimit && c.Result.TimeOfImpact == 0);
            foreach (bool all in new[] { false, true }) {
                var s = new MeshSweepCollision(a, ea, b, eb) { Options = o, CollectAll = all };
                Assert.Equal(MeshSweepStatus.Collision, s.Compute());
                Assert.True(s.EarliestTimeOfImpact == 0 && s.EarliestNearContactTime == 0);
                Assert.Contains(s.Contacts, c => c.Kind == SweepContactKind.EdgeTriangle);
            }
        }

        // no overlapping or touching start is reported as free, and no free one as touching at 0: random triangles on a coarse
        // grid (many of them coplanar, or touching at a corner or along an edge) against the exact test of all pairs
        [Theory]
        [InlineData(4, 3)]
        [InlineData(9, 2)]
        [InlineData(40, 4)]
        public void RandomStarts_AgainstAllTrianglePairs(int grid, int triangles)
        {
            var rnd = new Random(3527 + grid);
            int meet = 0, free = 0, crossing = 0;
            for (int round = 0; round < 700; ++round) {
                double unit = Math.Pow(2, rnd.Next(-3, 4));
                Vector3d shift = round % 3 == 0 ? V(632117.25, 5712043.5, 113.75) : Vector3d.Zero;
                DMesh3 soup(int n)
                {
                    var m = new DMesh3();
                    while (m.TriangleCount < n) {
                        Vector3d p() => unit * V(rnd.Next(grid), rnd.Next(grid), rnd.Next(grid)) + shift;
                        Vector3d a = p(), b = p(), c = p();
                        if ((b - a).Cross(c - a) == Vector3d.Zero) continue;
                        m.AppendTriangle(m.AppendVertex(a), m.AppendVertex(b), m.AppendVertex(c));
                    }
                    return m;
                }
                DMesh3 ma = soup(rnd.Next(1, triangles + 1)), mb = soup(rnd.Next(1, triangles + 1));
                bool want = surfaces_meet(ma, mb);
                if (want) ++meet; else ++free;
                Vector3d move = round % 4 == 0 ? Vector3d.Zero : unit * V(rnd.Next(-grid, grid + 1), rnd.Next(-grid, grid + 1), rnd.Next(-grid, grid + 1));
                foreach (bool certify in new[] { false, true })
                    foreach (bool all in new[] { false, true }) {
                        var s = new MeshSweepCollision(ma, moved(ma, x => x + move), mb, moved(mb, x => x)) { ExactCertification = certify, CollectAll = all, Parallel = false };
                        s.Compute();
                        string at = $"round {round} move {move} exact {certify} all {all}: {s.Status} at {s.EarliestTimeOfImpact:R}";
                        if (want) {
                            Assert.True(s.Status == MeshSweepStatus.Collision && s.EarliestTimeOfImpact == 0, at);
                            if (certify) Assert.True(s.ExactEarliestTimeOfImpact.CompareTo(ExactCcdTime.Zero) == 0, at);
                        } else if (certify)
                            Assert.True(s.Status == MeshSweepStatus.NoCollision || s.ExactEarliestTimeOfImpact.CompareTo(ExactCcdTime.Zero) > 0, at);
                        else {
                            Assert.DoesNotContain(s.Contacts, c => c.Kind == SweepContactKind.EdgeTriangle);
                            if (move == Vector3d.Zero) Assert.True(s.Status == MeshSweepStatus.NoCollision, at);     // (at least 1e-3 apart)
                        }
                        if (s.Contacts.Any(c => c.Kind == SweepContactKind.EdgeTriangle)) ++crossing;
                    }
            }
            Assert.True(meet > 100 && free > 100 && crossing > 100, $"{meet} meet, {free} free, {crossing} crossing");
        }

        // two boxes that overlap, one turned: every crossing edge is found, the same ones in every frame
        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void OverlappingBoxes_Invariance(string name)
        {
            Similarity sim = Similarity.ByName(name);
            DMesh3 a = box(Vector3d.Zero, 1), b = box(V(0.45, 0.31, 0.23), 1, Matrix3d.AxisAngleD(V(1, 2, 3).Normalized, 23));
            (MeshSweepCollision, List<SweepContact>) run(Func<Vector3d, Vector3d> f, bool certify)
            {
                DMesh3 fa = map(a, f), fb = map(b, f);
                var s = new MeshSweepCollision(fa, moved(a, x => f(x + V(0.125, 0, 0))), fb, moved(b, f)) { ExactCertification = certify, SolidParts = true };
                Assert.Equal(MeshSweepStatus.Collision, s.Compute());
                Assert.Equal(0, s.EarliestTimeOfImpact);
                return (s, s.Contacts.Where(c => c.Kind == SweepContactKind.EdgeTriangle).ToList());
            }
            foreach (bool certify in new[] { false, true }) {
                var (s0, c0) = run(x => x, certify);
                var (s1, c1) = run(sim.Apply, certify);
                Assert.True(c0.Count >= 6 && c0.Any(c => c.FirstOfMeshA) && c0.Any(c => c.FirstOfMeshA == false), $"{c0.Count}");
                Assert.Equal(c0, c1);
                if (sim.IsExact) Assert.Equal(s0.Contacts, s1.Contacts);
            }
        }

        // surfaces that only touch at the start: a collision at 0 as before, without a crossing edge; a clean mesh that rests has
        // no contact with itself (the pairs that share a vertex are left out)
        [Fact]
        public void TouchingStart_HasNoCrossingEdge()
        {
            DMesh3 a = box(Vector3d.Zero, 1);
            foreach (Vector3d c in new[] { V(1, 0, 0), V(1, 1, 0), V(1, 1, 1), V(1, 0.25, 0.125) }) {
                DMesh3 b = box(c, 1);
                var s = new MeshSweepCollision(a, moved(a, x => x), b, moved(b, x => x + V(0.5, 0, 0)));
                Assert.Equal(MeshSweepStatus.Collision, s.Compute());
                Assert.Equal(0, s.EarliestTimeOfImpact);
                Assert.NotEmpty(s.Contacts);
                Assert.DoesNotContain(s.Contacts, x => x.Kind == SweepContactKind.EdgeTriangle);
            }
            DMesh3 m = sphere(Vector3d.Zero, 1, 6);
            Assert.Equal(MeshSweepStatus.NoCollision, new MeshSweepCollision(m, moved(m, x => 2 * x)).Compute());
        }

        // resting parts a rounding unit apart are free: the padding of the moving boxes does not reach the solver
        [Fact]
        public void PartsARoundingUnitApart_AreFree()
        {
            DMesh3 a = box(Vector3d.Zero, 1);
            foreach (Vector3d f in new[] { V(1, 0, 0), V(0, 1, 0), V(0, 0, -1) })
                foreach (Vector3d move in new[] { Vector3d.Zero, V(3 * f.y, 3 * f.z, 3 * f.x) }) {
                    DMesh3 b = map(box(f, 1), x => V(near(x.x, f.x), near(x.y, f.y), near(x.z, f.z)));
                    var s = new MeshSweepCollision(a, moved(a, x => x), b, moved(b, x => x + move));
                    Assert.Equal(MeshSweepStatus.NoCollision, s.Compute());
                    s.CollectAll = true;
                    Assert.Equal(MeshSweepStatus.NoCollision, s.Compute());
                }
            // the coordinates in the plane of the touching faces, one step away
            double near(double x, double f) => f != 0 && x == 0.5 * f ? x * (1 + 1.0 / (1L << 52)) : x;
        }

        // ---- parts inside a solid

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void SolidParts_FindsAPartWhollyInside(string name)
        {
            Similarity sim = Similarity.ByName(name);
            DMesh3 outer = map(sphere(Vector3d.Zero, 2, 5), sim.Apply), inner = map(box(V(0.25, 0, 0), 0.5), sim.Apply);
            DMesh3 beside = map(box(V(4, 0, 0), 0.5), sim.Apply);
            // two parts, the second one inside
            DMesh3 two = joined(beside, moved(beside, x => x), inner, moved(inner, x => x), out Vector3d[] _);
            // a shell around the small box: the box is in the cavity, outside the solid
            DMesh3 wall = map(box(V(0.25, 0, 0), 1), sim.Apply);
            wall.ReverseOrientation();
            DMesh3 shell = joined(outer, moved(outer, x => x), wall, moved(wall, x => x), out Vector3d[] _);
            foreach (bool all in new[] { false, true })
                foreach (bool certify in new[] { false, true }) {
                    MeshSweepCollision run(DMesh3 p, DMesh3 q, bool solid)
                    {
                        var s = new MeshSweepCollision(p, moved(p, x => x), q, moved(q, x => x)) { SolidParts = solid, CollectAll = all, ExactCertification = certify };
                        s.Compute();
                        return s;
                    }
                    Assert.Equal(MeshSweepStatus.NoCollision, run(inner, outer, false).Status);
                    foreach (bool swap in new[] { false, true }) {
                        MeshSweepCollision s = swap ? run(outer, inner, true) : run(inner, outer, true);
                        Assert.Equal((MeshSweepStatus.Collision, 0.0, 0.0), (s.Status, s.EarliestTimeOfImpact, s.EarliestNearContactTime));
                        SweepContact c = Assert.Single(s.Contacts, x => x.Kind == SweepContactKind.VertexInSolid);
                        Assert.Equal((swap == false, 0, -1), (c.FirstOfMeshA, c.First, c.Second));
                        Assert.Equal(certify, s.ExactEarliestTimeOfImpact.HasValue);
                    }
                    // (inside out: the same surface and the same part inside)
                    DMesh3 insideOut = new DMesh3(outer, true);
                    insideOut.ReverseOrientation();
                    Assert.Equal(MeshSweepStatus.Collision, run(inner, insideOut, true).Status);
                    // on its way out the part meets the surface later: only the start counts, unless every pair is asked for
                    var leaving = new MeshSweepCollision(inner, moved(inner, x => x + sim.Scale * V(4, 0, 0)), outer, moved(outer, x => x)) { SolidParts = true, CollectAll = all, ExactCertification = certify };
                    Assert.Equal((MeshSweepStatus.Collision, 0.0), (leaving.Compute(), leaving.EarliestTimeOfImpact));
                    Assert.Equal(all, leaving.Contacts.Count > 1);
                    MeshSweepCollision t = run(two, outer, true);
                    Assert.Equal(beside.MaxVertexID, Assert.Single(t.Contacts, x => x.Kind == SweepContactKind.VertexInSolid).First);
                    Assert.Equal(MeshSweepStatus.NoCollision, run(beside, outer, true).Status);
                    Assert.Equal(MeshSweepStatus.NoCollision, run(inner, shell, true).Status);
                    Assert.Equal(MeshSweepStatus.NoCollision, run(shell, inner, true).Status);
                }
        }

        [Fact]
        public void SolidParts_NeedsClosedOrientedMeshes()
        {
            DMesh3 a = box(Vector3d.Zero, 1), b = box(V(0.1, 0, 0), 0.5);
            DMesh3 open = new DMesh3(a);
            open.RemoveTriangle(0);
            DMesh3 turned = new DMesh3(a, true);
            turned.ReverseTriOrientation(0);
            MeshSweepStatus run(DMesh3 p, DMesh3 q) => new MeshSweepCollision(p, moved(p, x => x), q, moved(q, x => x)) { SolidParts = true }.Compute();
            foreach (DMesh3 bad in new[] { open, turned }) {
                Assert.Equal(MeshSweepStatus.InvalidInput, run(bad, b));
                Assert.Equal(MeshSweepStatus.InvalidInput, run(b, bad));
            }
            Assert.Equal(MeshSweepStatus.Collision, run(a, b));
            Assert.Equal(MeshSweepStatus.InvalidInput, new MeshSweepCollision(a, moved(a, x => x)) { SolidParts = true }.Compute());
            var empty = new DMesh3();
            Assert.Equal(MeshSweepStatus.NoCollision, run(a, empty));
            Assert.Equal(MeshSweepStatus.NoCollision, run(empty, a));
        }

        // ---- the search in the order of time

        // the first contacts of a sweep from the results of every pair: no broad phase, no order, no bound
        static (double toi, double near, List<SweepContact> contacts) from_all_pairs(DMesh3 a, Vector3d[] ea, DMesh3 b, Vector3d[] eb, CcdOptions o)
        {
            bool self = b == null;
            var list = new List<SweepContact>();
            var solver = new CcdSolver();
            void solve(SweepContactKind kind, bool ofA, int first, int second, Vector3d[] s, Vector3d[] e)
            {
                solver.Set(s[0], s[1], s[2], s[3], e[0], e[1], e[2], e[3]);
                CcdResult r = solver.Solve(kind == SweepContactKind.VertexTriangle, o);
                if (r.Status != CcdStatus.NoCollision)
                    list.Add(new SweepContact { Kind = kind, FirstOfMeshA = ofA, First = first, Second = second, Result = r, ExactTime = ExactCcdTime.NoContact });
            }
            void vertices(DMesh3 vm, Vector3d[] ve, DMesh3 tm, Vector3d[] te, bool ofA)
            {
                foreach (int v in vm.VertexIndices())
                    foreach (int tid in tm.TriangleIndices()) {
                        Index3i t = tm.GetTriangle(tid);
                        if (self && (t.a == v || t.b == v || t.c == v)) continue;
                        solve(SweepContactKind.VertexTriangle, ofA, v, tid, new[] { vm.GetVertex(v), tm.GetVertex(t.a), tm.GetVertex(t.b), tm.GetVertex(t.c) },
                            new[] { ve[v], te[t.a], te[t.b], te[t.c] });
                    }
            }
            vertices(a, ea, self ? a : b, self ? ea : eb, true);
            if (self == false) vertices(b, eb, a, ea, false);
            DMesh3 m2 = self ? a : b;
            Vector3d[] e2 = self ? ea : eb;
            foreach (int x in a.EdgeIndices())
                foreach (int y in m2.EdgeIndices()) {
                    Index2i p = a.GetEdgeV(x), q = m2.GetEdgeV(y);
                    if (self && (y <= x || p.a == q.a || p.a == q.b || p.b == q.a || p.b == q.b)) continue;
                    solve(SweepContactKind.EdgeEdge, true, x, y, new[] { a.GetVertex(p.a), a.GetVertex(p.b), m2.GetVertex(q.a), m2.GetVertex(q.b) },
                        new[] { ea[p.a], ea[p.b], e2[q.a], e2[q.b] });
                }
            double near = double.PositiveInfinity;
            foreach (SweepContact c in list)
                if (c.Result.Status == CcdStatus.Collision) near = Math.Min(near, c.Result.NearContactTime);
            list.RemoveAll(c => c.Result.TimeOfImpact > near);
            double toi = o.TimeLimit < 1 ? o.TimeLimit : double.PositiveInfinity;
            foreach (SweepContact c in list) toi = Math.Min(toi, c.Result.TimeOfImpact);
            return (toi, near, list.OrderBy(c => c.Result.TimeOfImpact).ThenBy(c => c.Kind).ThenBy(c => c.FirstOfMeshA ? 0 : 1).ThenBy(c => c.First).ThenBy(c => c.Second).ToList());
        }

        static void small_work(MeshSweepCollision s, int kind)
        {
            if (kind == 0) return;
            // (1: the jobs only; 2: a short serial start, then groups of a few jobs and pairs)
            s.SerialNodePairs = kind == 1 ? 0 : 9; s.SerialBoxes = kind == 1 ? 0 : 50; s.JobPrimitives = kind == 1 ? 1 : 20;
            s.GroupPairs = kind == 1 ? 1 : 300; s.SolvePairs = kind == 1 ? 1 : 10; s.AbandonChunk = kind == 1 ? 1 : 5;
        }

        // the search gives the times, the status and the contacts (with every field of their results) of the search over all pairs:
        // short and long ways, A against B and one mesh, minimum separations, a time limit, with much and with little work per step
        [Theory]
        [InlineData(0)]
        [InlineData(1)]
        public void TimeOrder_EqualsAllPairs(int mode)
        {
            var rnd = new Random(3528 + mode);
            int hits = 0, misses = 0;
            long abandoned = 0;
            for (int round = 0; round < 24; ++round) {
                DMesh3 a = sphere(Vector3d.Zero, 1, 3), b = sphere(V(2.1, 0.5 * rnd.NextDouble(), 0.1), 1, 3);
                double length = new[] { 0.05, 0.5, 1.5, 8, 60 }[round % 5], twist = rnd.NextDouble();
                Vector3d dir = V(1, 0.6 * rnd.NextDouble() - 0.3, 0.6 * rnd.NextDouble() - 0.3);
                if (length > 2) a = map(a, x => x - 0.4 * length * dir);
                Vector3d[] ea = moved(a, x => x + length * dir + twist * V(0, 0.3 * x.z, -0.3 * x.y)), eb = moved(b, x => x), end = null;
                DMesh3 m = mode == 1 ? joined(a, ea, b, eb, out end) : null;
                var o = new CcdOptions { MinSeparation = (round % 3) * 0.01, TimeLimit = round % 4 == 3 ? 0.375 : 1 };
                var want = mode == 1 ? from_all_pairs(m, end, null, null, o) : from_all_pairs(a, ea, b, eb, o);
                if (want.contacts.Count > 0) ++hits; else ++misses;
                for (int work = 0; work < 3; ++work)
                    foreach (bool parallel in new[] { false, true }) {
                        var s = mode == 1 ? new MeshSweepCollision(m, end) : new MeshSweepCollision(a, ea, b, eb);
                        s.Options = o; s.Parallel = parallel;
                        small_work(s, work);
                        s.Compute();
                        Assert.Equal(want.contacts.Count > 0 ? MeshSweepStatus.Collision : MeshSweepStatus.NoCollision, s.Status);
                        Assert.Equal(want.toi, s.EarliestTimeOfImpact);
                        Assert.Equal(want.near, s.EarliestNearContactTime);
                        Assert.Equal(want.contacts, s.Contacts);
                        abandoned += s.PairsAbandoned;
                    }
            }
            Assert.True(hits > 8 && misses > 1 && abandoned > 0, $"{hits} hits, {misses} misses, {abandoned} abandoned");
        }

        // starts that touch or cross (every contact at time 0 stays, with the crossing edges), and loose triangles that each move their own way
        [Theory]
        [InlineData(0)]
        [InlineData(1)]
        [InlineData(2)]
        public void TimeOrder_EqualsAllPairs_StartsAndSoups(int mode)
        {
            var rnd = new Random(77 + mode);
            int at0 = 0, later = 0;
            for (int round = 0; round < 40; ++round) {
                DMesh3 a, b;
                Vector3d[] ea, eb;
                if (mode == 0) {
                    a = box(Vector3d.Zero, 1);
                    b = box(0.25 * V(rnd.Next(5), rnd.Next(5), rnd.Next(1, 5)), 1);
                    Vector3d move = V(rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5);
                    ea = moved(a, x => x); eb = moved(b, x => x + move);
                } else {
                    DMesh3 soup()
                    {
                        var m = new DMesh3();
                        for (int k = 0; k < 30; ++k) {
                            Vector3d c = (round % 2 == 0 ? 3 : 2) * V(rnd.NextDouble(), rnd.NextDouble(), rnd.NextDouble());
                            Vector3d p() => c + 0.2 * V(rnd.NextDouble(), rnd.NextDouble(), rnd.NextDouble());
                            m.AppendTriangle(m.AppendVertex(p()), m.AppendVertex(p()), m.AppendVertex(p()));
                        }
                        return m;
                    }
                    a = soup(); b = soup();
                    Vector3d[] ways = Enumerable.Range(0, 60).Select(k => V(rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5)).ToArray();
                    ea = new Vector3d[90]; eb = new Vector3d[90];
                    for (int v = 0; v < 90; ++v) { ea[v] = a.GetVertex(v) + ways[v / 3]; eb[v] = b.GetVertex(v) + ways[30 + v / 3]; }
                }
                var o = new CcdOptions { MinSeparation = (round % 3) * 0.001 };
                Vector3d[] end = null;
                DMesh3 one = mode == 2 ? joined(a, ea, b, eb, out end) : null;
                var want = mode == 2 ? from_all_pairs(one, end, null, null, o) : from_all_pairs(a, ea, b, eb, o);
                for (int work = 0; work < 3; ++work) {
                    var s = mode == 2 ? new MeshSweepCollision(one, end) : new MeshSweepCollision(a, ea, b, eb);
                    s.Options = o;
                    small_work(s, work);
                    s.Compute();
                    bool crossing = s.Contacts.Any(c => c.Kind == SweepContactKind.EdgeTriangle);
                    double near = crossing ? 0 : want.near;
                    Assert.Equal((crossing ? 0 : want.toi, near), (s.EarliestTimeOfImpact, s.EarliestNearContactTime));
                    Assert.Equal(want.contacts.Where(c => c.Result.TimeOfImpact <= near), s.Contacts.Where(c => c.Kind != SweepContactKind.EdgeTriangle));
                    if (near == 0) ++at0; else if (near < 1) ++later;
                }
            }
            Assert.True(mode == 0 ? at0 > 80 : later > 40, $"{at0} at the start, {later} later");
        }

        // A point that cuts the corner of a triangle within the solver's error: the solver reports a near contact although the two
        // never have a common box. The search has to find the pair whatever its order, so its boxes are widened by that error.
        [Fact]
        public void CuttingACorner_WithinTheError()
        {
            var rnd = new Random(8);
            int hits = 0, misses = 0;
            for (int i = 0; i < 400; ++i) {
                DMesh3 b = triangle(V(0, 0, -1), V(0, 0, 1), V(-1, -Math.Pow(2, 6 * rnd.NextDouble() - 3), 0));
                double gap = Math.Pow(10, -4 - 13 * rnd.NextDouble()), mid = rnd.NextDouble() * 0.5 + 0.25;
                // from beyond x = 0 to beyond y = 0: at the time mid it is gap away from the edge x = y = 0 on both axes
                var a = new DMesh3();
                double z = rnd.NextDouble() - 0.5;
                a.AppendVertex(V(gap + mid, gap - mid, z));
                Vector3d[] ea = { V(gap + mid - 1, gap - mid + 1, z) }, eb = moved(b, x => x);
                var o = new CcdOptions { Tolerance = i % 2 == 0 ? 1e-3 : double.NaN };
                var want = from_all_pairs(a, ea, b, eb, o);
                for (int work = 0; work < 3; ++work) {
                    var s = new MeshSweepCollision(a, ea, b, eb) { Options = o };
                    small_work(s, work);
                    s.Compute();
                    Assert.Equal((want.toi, want.near), (s.EarliestTimeOfImpact, s.EarliestNearContactTime));
                    Assert.Equal(want.contacts, s.Contacts);
                }
                if (want.contacts.Count > 0) ++hits; else ++misses;
            }
            Assert.True(hits > 50 && misses > 50, $"{hits} hits, {misses} misses");
        }

        // faces that meet at one time: many pairs have a time of impact within the tolerance of the earliest near contact, and each of
        // them is a contact; a bound from the times of impact instead of the near times would drop some
        [Theory]
        [InlineData(0.5, 0, 1e-6)]
        [InlineData(1, 0.01, 1e-6)]
        [InlineData(2, 0.02, 0.2)]
        [InlineData(1, 0.01, 0.05)]
        [InlineData(0.5, 0, 0.1)]
        public void FaceContact_KeepsEveryContact(double dx, double ms, double timeTolerance)
        {
            DMesh3 a = box(V(-0.5, 0, 0), 1), b = box(V(0.75, 0.25, 0.125), 1);
            Vector3d[] ea = moved(a, x => x + V(dx, 0, 0)), eb = moved(b, x => x);
            var o = new CcdOptions { MinSeparation = ms, TimeTolerance = timeTolerance };
            var want = from_all_pairs(a, ea, b, eb, o);
            Assert.True(want.contacts.Count >= 8, $"{want.contacts.Count} contacts");
            for (int work = 0; work < 3; ++work) {
                var s = new MeshSweepCollision(a, ea, b, eb) { Options = o };
                small_work(s, work);
                Assert.Equal(MeshSweepStatus.Collision, s.Compute());
                Assert.Equal((want.toi, want.near), (s.EarliestTimeOfImpact, s.EarliestNearContactTime));
                Assert.Equal(want.contacts, s.Contacts);
            }
        }

        // with an iteration limit: the time of impact stays a lower bound of the exact first contact, and every contact is one of
        // all pairs, with its result
        [Fact]
        public void IterationLimit_StaysConservative()
        {
            var rnd = new Random(41);
            int limited = 0;
            for (int round = 0; round < 60; ++round) {
                DMesh3 a = sphere(Vector3d.Zero, 1, 3), b = sphere(V(2.1, 0.4 * rnd.NextDouble(), 0.1), 1, 3);
                Vector3d[] ea = moved(a, x => x + (0.2 + 0.2 * (round % 12)) * V(1, 0.1 + 0.2 * rnd.NextDouble(), 0) + 0.3 * rnd.NextDouble() * V(0, x.z, -x.y)), eb = moved(b, x => x);
                var o = new CcdOptions { MaxIterations = 2 + 3 * (round % 30) };
                var want = from_all_pairs(a, ea, b, eb, o);
                var exactSweep = new MeshSweepCollision(a, ea, b, eb) { ExactCertification = true };
                exactSweep.Compute();
                List<SweepContact> first = null;
                for (int work = 0; work < 3; ++work) {
                    var s = new MeshSweepCollision(a, ea, b, eb) { Options = o };
                    small_work(s, work);
                    s.Compute();
                    if (s.Status == MeshSweepStatus.IterationLimit) ++limited;
                    Assert.Equal(want.near, s.EarliestNearContactTime);
                    Assert.True(s.EarliestTimeOfImpact >= want.toi && s.EarliestTimeOfImpact <= exactSweep.EarliestNearContactTime, $"round {round}");
                    if (exactSweep.Status == MeshSweepStatus.Collision) Assert.NotEqual(MeshSweepStatus.NoCollision, s.Status);
                    Assert.All(s.Contacts, c => Assert.Contains(c, want.contacts));
                    if (first == null) first = s.Contacts;
                    Assert.Equal(first, s.Contacts);
                }
            }
            Assert.True(limited > 3, $"{limited}");
        }

        // serial, parallel (repeated) and any order of the parallel loops: the same output and counts; reuse with other options
        // and ways between the runs gives the fresh results
        [Fact]
        public void TimeOrder_DeterministicAndReusable()
        {
            DMesh3 a = sphere(V(-3, 0, 0), 1, 7), b = map(sphere(V(0.3, 0.4, 0.1), 1, 7), x => V(x.x, 1.3 * x.y, x.z));
            Vector3d[] ea = moved(a, x => x + V(6, 0.1 * x.y, 0)), eb = moved(b, x => x), end;
            DMesh3 m = joined(a, ea, b, eb, out end);
            foreach (bool self in new[] { false, true })
                foreach (bool certify in new[] { false, true }) {
                    (List<SweepContact>, double, double, long, long) run(bool parallel, int? order)
                    {
                        var s = self ? new MeshSweepCollision(m, end) : new MeshSweepCollision(a, ea, b, eb);
                        s.Parallel = parallel; s.ExactCertification = certify;
                        small_work(s, 2);
                        gParallel.SerialOnThisThread = order.HasValue;
                        gParallel.SerialOrderOnThisThread = order ?? 0;
                        try { s.Compute(); } finally { gParallel.SerialOnThisThread = false; gParallel.SerialOrderOnThisThread = 0; }
                        Assert.Equal(MeshSweepStatus.Collision, s.Status);
                        return (s.Contacts, s.EarliestTimeOfImpact, s.EarliestNearContactTime, s.CandidatePairCount, s.PairsAbandoned);
                    }
                    var serial = run(false, null);
                    foreach (var other in new[] { run(true, null), run(true, null), run(true, -1), run(true, 12345) }) {
                        Assert.Equal(serial.Item1, other.Item1);
                        Assert.Equal((serial.Item2, serial.Item3, serial.Item4, serial.Item5), (other.Item2, other.Item3, other.Item4, other.Item5));
                    }
                }
            var sweep = new MeshSweepCollision(a, ea, b, eb);
            sweep.Compute();
            var first = (sweep.Contacts, sweep.EarliestTimeOfImpact, sweep.CandidatePairCount, sweep.PairsAbandoned);
            sweep.CollectAll = true;
            sweep.Compute();
            Assert.Equal(0, sweep.PairsAbandoned);
            Assert.True(sweep.Contacts.Count > first.Item1.Count);
            sweep.CollectAll = false;
            sweep.SetEndPositions(moved(a, x => x - V(5, 0, 0)));
            Assert.Equal(MeshSweepStatus.NoCollision, sweep.Compute());
            Assert.Equal(0, sweep.CandidatePairCount);
            sweep.SetEndPositions(ea);
            sweep.Compute();
            Assert.Equal(first.Item1, sweep.Contacts);
            Assert.Equal((first.Item2, first.Item3, first.Item4), (sweep.EarliestTimeOfImpact, sweep.CandidatePairCount, sweep.PairsAbandoned));
        }

        // #3528: parts that cross each other's way over many times their size: the pairs of the whole step grow with the square of
        // the triangle count (every box spans the way), those of the search do not
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void LongWay_FewCandidates(bool miss)
        {
            Vector3d dir = V(1, 0.37, -0.29).Normalized;
            foreach (int ev in new[] { 8, 16, 32 }) {
                DMesh3 b = sphere(Vector3d.Zero, 0.5, ev);
                Vector3d beside = miss ? dir.Cross(Vector3d.AxisZ).Normalized * 1.02 : Vector3d.Zero;
                DMesh3 a = map(b, x => x - 25 * dir + beside);
                var s = new MeshSweepCollision(a, moved(a, x => x + 50 * dir), b, moved(b, x => x));
                Assert.Equal(miss ? MeshSweepStatus.NoCollision : MeshSweepStatus.Collision, s.Compute());
                if (miss == false) Assert.True(s.EarliestTimeOfImpact > 0.479 && s.EarliestTimeOfImpact < 0.4825, $"{s.EarliestTimeOfImpact:R}");
                Assert.True(s.CandidatePairCount < 4 * a.TriangleCount, $"{s.CandidatePairCount} candidates for {a.TriangleCount} triangles");
            }
        }

        // ---- the moving boxes

        static ExactDyadic D(double x) => ExactDyadic.Of(x);
        static ExactDyadic at(double p0, double p1, double t) => D(p0) + D(t) * (D(p1) - D(p0));

        // the exact boxes at time t are more than distance apart on some axis
        static bool apart(double[] a, double[] b, double t, double distance)
        {
            for (int c = 0; c < 3; ++c) {
                if (ExactDyadic.Compare(at(a[c], a[6 + c], t) - at(b[3 + c], b[9 + c], t), D(distance)) > 0) return true;
                if (ExactDyadic.Compare(at(b[c], b[6 + c], t) - at(a[3 + c], a[9 + c], t), D(distance)) > 0) return true;
            }
            return false;
        }

        // the rounded times of a sign change: never on the wrong side of the exact one, subnormal ones included
        [Fact]
        public void MovingBoxes_CrossingTimesAreBounds()
        {
            var rnd = new Random(50);
            for (int i = 0; i < 20000; ++i) {
                double g0 = Math.Pow(2, rnd.Next(-1060, 900)) * (1 + rnd.NextDouble()), g1 = -g0 * Math.Pow(2, rnd.Next(-3, 4)) * (1 + rnd.NextDouble());
                if (i % 2 == 0) g1 = -Math.Pow(2, rnd.Next(-1060, 900)) * (1 + rnd.NextDouble());
                if (i % 4 == 1) { g0 = -g0; g1 = -g1; }
                double lo = MovingBoxTree.crossing_below(g0, g1), hi = MovingBoxTree.crossing_above(g0, g1);
                // lo |g0 - g1| <= |g0| <= hi |g0 - g1|, exactly
                ExactDyadic size = D(Math.Abs(g0)) + D(Math.Abs(g1)), part = D(Math.Abs(g0));
                Assert.True(ExactDyadic.Compare(D(lo) * size, part) <= 0 && ExactDyadic.Compare(D(hi) * size, part) >= 0, $"{g0:R} {g1:R}: {lo:R} {hi:R}");
            }
        }

        // Meet: before first (and at every time, if it says never) the boxes are apart, exactly; at first they are not, but for
        // the padding. Mixed magnitudes, small and huge ones, equal faces and times.
        [Theory]
        [InlineData(1)]
        [InlineData(1e-300)]
        [InlineData(5e-324)]
        [InlineData(1e290)]
        public void MovingBoxes_AgainstExactPositions(double unit)
        {
            var rnd = new Random(12);
            int never = 0, late = 0, close = 0;
            for (int i = 0; i < 6000; ++i) {
                double coord() => i % 3 == 0 ? rnd.Next(-4, 5) * unit : i % 3 == 1 ? (rnd.NextDouble() - 0.5) * 8 * unit : (rnd.NextDouble() - 0.5) * unit * Math.Pow(2, rnd.Next(-60, 4));
                double[] moving()
                {
                    var x = new double[12];
                    for (int c = 0; c < 3; ++c)
                        for (int k = 0; k < 2; ++k) {
                            double p = coord(), q = coord();
                            x[6 * k + c] = Math.Min(p, q);
                            x[6 * k + 3 + c] = i % 2 == 0 ? Math.Min(p, q) : Math.Max(p, q);
                        }
                    return x;
                }
                double[] a = moving(), b = moving();
                double distance = i % 5 == 0 ? (i % 4 == 0 ? 1e-6 : 0.1) * unit : 0, tmax = i % 4 == 0 ? 0.625 : 1, m = 8 * unit;
                double pad = MovingBoxTree.SafePad(distance, m), first;
                if (i % 5 == 0 && i % 2 == 0) {
                    // the bounds of one axis a few rounding units from the distance
                    double step(double x, int n) => x + n * (Math.Abs(x) * (1.0 / (1L << 53)));
                    int c = rnd.Next(3);
                    a[c] = step(b[3 + c] + distance, rnd.Next(-2, 3)); a[6 + c] = step(b[9 + c] + distance, rnd.Next(-2, 3));
                    a[3 + c] = a[c] + unit; a[9 + c] = a[6 + c] + unit;
                    for (int d = 0; d < 3; ++d)
                        if (d != c) { a[d] = a[6 + d] = b[d] = b[6 + d] = 0; a[3 + d] = a[9 + d] = b[3 + d] = b[9 + d] = unit; }
                }
                bool meet = MovingBoxTree.Meet(a, 0, b, 0, pad, tmax, out first);
                if (meet) Assert.InRange(first, 0, tmax);
                var times = new List<double> { 0, tmax };
                for (int k = 0; k < 12; ++k) times.Add(tmax * rnd.NextDouble());
                if (meet) {
                    times = times.Select(t => t * first).ToList();
                    if (first > 0) { ++late; times.Add(first * (1 - 1.0 / (1L << 50))); }
                    times.RemoveAll(t => t >= first);
                } else {
                    ++never;
                    // (also the times at which one side of an axis stops separating)
                    for (int c = 0; c < 3; ++c)
                        foreach (var (g0, g1) in new[] { (a[c] - b[3 + c], a[6 + c] - b[9 + c]), (b[c] - a[3 + c], b[6 + c] - a[9 + c]) }) {
                            double z = (g0 - distance) / (g0 - g1);
                            if (z > 0 && z < tmax) times.Add(z);
                        }
                }
                foreach (double t in times)
                    Assert.True(apart(a, b, t, distance), $"box {i} at {t:R}, first {first:R} {meet}");
                // not needlessly early: at first (and a rounding of the time) they are within the padding, unless they part before
                if (meet && first > 0 && unit > 1e-300 && apart(a, b, Math.Min(tmax, first * (1 + 1.0 / (1L << 46))), distance + m * (1.0 / (1L << 40))) == false) ++close;
            }
            Assert.True(never > 300 && late > 300, $"{never} never, {late} late");
            if (unit > 1e-300) Assert.True(close >= late * 0.6, $"{close} of {late} close");
        }

        // the tree: the pairs of leaves that overlap at the start, once each, and every node's box holds its primitives' boxes
        [Fact]
        public void MovingBoxTree_AgainstAllPairs()
        {
            var rnd = new Random(77);
            foreach (int na in new[] { 0, 1, 8, 9, 200 })
                foreach (int nb in new[] { 1, 7, 90 })
                    foreach (int minJobs in new[] { 1, 40, 100000 }) {
                        double[] boxes(int n)
                        {
                            var x = new double[12 * n];
                            for (int i = 0; i < n; ++i)
                                for (int c = 0; c < 3; ++c)
                                    for (int k = 0; k < 2; ++k) {
                                        x[12 * i + 6 * k + c] = rnd.Next(12);
                                        x[12 * i + 6 * k + 3 + c] = x[12 * i + 6 * k + c] + rnd.Next(4);
                                    }
                            return x;
                        }
                        double[] a = boxes(na), b = boxes(nb);
                        MovingBoxTree ta = new MovingBoxTree(a, na, false), tb = new MovingBoxTree(b, nb, true);
                        var want = new List<(int, int)>();
                        for (int i = 0; i < na; ++i)
                            for (int j = 0; j < nb; ++j)
                                if (Enumerable.Range(0, 3).All(c => a[12 * i + c] <= b[12 * j + 3 + c] && b[12 * j + c] <= a[12 * i + 3 + c])) want.Add((i, j));
                        int jobs;
                        Action<int, Action<int, int>> run = ta.StartOverlaps(tb, minJobs, out jobs);
                        var got = new List<(int, int)>();
                        for (int k = 0; k < jobs; ++k) run(k, (i, j) => got.Add((ta.Primitive(i), tb.Primitive(j))));
                        Assert.Equal(want, got.OrderBy(x => x));
                        if (na == 0) continue;
                        // a node meets whatever one of its primitives meets, not later
                        for (int n = 0; ; n = ta.Left(n)) {
                            for (int i = ta.Start(n); i < ta.Start(n) + ta.Size(n); ++i)
                                for (int j = 0; j < nb; ++j)
                                    if (ta.PrimitivesMeet(i, tb, j, 1e-9, 1, out double t)) {
                                        Assert.True(ta.NodesMeet(n, tb, 0, 1e-9, 1, out double tn) && tn <= t);
                                        Assert.True(ta.PrimitiveMeetsNode(i, tb, 0, 1e-9, 1, out tn) && tn <= t);
                                    }
                            if (ta.IsLeaf(n)) break;
                        }
                    }
        }

        // a flat blade of n parts along z
        static DMesh3 blade(int n, double halfWidth, double length)
        {
            var m = new DMesh3();
            for (int i = 0; i <= n; ++i) {
                m.AppendVertex(V(-halfWidth, 0, length * i / n - 0.5 * length));
                m.AppendVertex(V(halfWidth, 0, length * i / n - 0.5 * length));
            }
            for (int i = 0; i < n; ++i) {
                m.AppendTriangle(2 * i, 2 * i + 1, 2 * i + 3);
                m.AppendTriangle(2 * i, 2 * i + 3, 2 * i + 2);
            }
            return m;
        }

        static void assert_same(MeshSweepCollision want, MeshSweepCollision got, string at)
        {
            Assert.True(want.Status == got.Status, $"{at}: {want.Status} {got.Status}");
            Assert.Equal(want.EarliestTimeOfImpact, got.EarliestTimeOfImpact);
            Assert.Equal(want.EarliestNearContactTime, got.EarliestNearContactTime);
            Assert.Equal(0, want.ExactEarliestTimeOfImpact.CompareTo(got.ExactEarliestTimeOfImpact));
            Assert.Equal(want.Contacts, got.Contacts);
        }

        // #3756: leaving out what is far from the other mesh changes no field of the result: blades, triangles on a coarse grid
        // (step boxes that just touch, in either order of the meshes), loose vertices, holes in the ids, minimum separations
        // (gaps of exactly that size too) and their rounding, a time limit, the exact mode, every contact
        [Theory]
        [InlineData(0)]
        [InlineData(1)]
        [InlineData(2)]
        public void FarPartsLeftOut_SameResult(int mode)
        {
            var rnd = new Random(3756 + mode);
            int hits = 0, free = 0, fewer = 0;
            for (int round = 0; round < 150; ++round) {
                DMesh3 a, b;
                Func<Vector3d, Vector3d> move;
                if (mode == 0) {
                    double side = rnd.Next(3) * 0.4;
                    Matrix3d turn = Matrix3d.AxisAngleD(V(1, 2, 3).Normalized, 30 * rnd.NextDouble());
                    a = map(blade(8, 0.05, 1.8), x => turn * x + V(side, -0.75, 0));
                    b = sphere(Vector3d.Zero, 0.5, 6);
                    Vector3d d = V(0.2 * rnd.NextDouble(), 0.6 * rnd.NextDouble(), 0.1);
                    move = x => x + d + 0.1 * V(0, x.z, 0);
                } else {
                    // loose triangles and vertices on a grid of 1/4 (mode 2: beside UTM-like coordinates that are not multiples of the gap)
                    Vector3d origin = mode == 2 ? V(345678.1, 5678901.3, 87.7) : Vector3d.Zero;
                    DMesh3 soup(int n, Vector3d at, int cells)
                    {
                        var m = new DMesh3();
                        for (int i = 0; i < 3 * n; ++i) m.AppendVertex(origin + 0.25 * V(rnd.Next(cells), rnd.Next(cells), rnd.Next(cells)) + at);
                        for (int i = 0; i < n; ++i) m.AppendTriangle(3 * i, 3 * i + 1, 3 * i + 2);
                        for (int i = rnd.Next(3); i > 0; --i) m.AppendVertex(origin + 0.25 * V(rnd.Next(9), rnd.Next(9), rnd.Next(9)));
                        for (int i = rnd.Next(3); i > 0; --i) m.RemoveTriangle(rnd.Next(1, n), i == 1, false);
                        return m;
                    }
                    a = soup(4, 0.25 * V(rnd.Next(-3, 8), rnd.Next(-3, 8), rnd.Next(8)), 4);
                    b = soup(14, Vector3d.Zero, 9);
                    Vector3d d = 0.25 * V(rnd.Next(-3, 4), rnd.Next(-3, 4), rnd.Next(-1, 2));
                    move = x => x + d;
                }
                Vector3d[] ea = moved(a, move), eb = moved(b, x => x);
                double ms = round % 3 == 0 ? 0 : round % 3 == 1 ? 0.25 : 0.01 * rnd.NextDouble();
                foreach (bool swap in new[] { false, true })
                    foreach (int kind in new[] { 0, 1, 2 }) {
                        MeshSweepCollision run(bool leaveOut)
                        {
                            var s = swap ? new MeshSweepCollision(b, eb, a, ea) : new MeshSweepCollision(a, ea, b, eb);
                            s.LeaveOutFar = leaveOut;
                            s.CollectAll = kind == 1;
                            s.ExactCertification = kind == 2;
                            s.Parallel = round % 2 == 0;
                            s.Options = new CcdOptions { MinSeparation = kind == 2 ? 0 : ms, TimeLimit = round % 5 == 4 ? 0.5 : 1 };
                            s.Compute();
                            return s;
                        }
                        MeshSweepCollision want = run(false), got = run(true);
                        assert_same(want, got, $"round {round} swap {swap} kind {kind}");
                        if (want.Status == MeshSweepStatus.Collision) ++hits; else ++free;
                        if (got.PreparedPrimitives < want.PreparedPrimitives) ++fewer;
                    }
            }
            Assert.True(hits > 100 && free > 50 && fewer > 100, $"{hits} hits, {free} free, {fewer} with fewer primitives");
        }

        // a vertex without a triangle touches at the end of its way, beyond every triangle of its mesh; the meshes' boxes only touch
        [Theory]
        [InlineData(0.0)]
        [InlineData(0.25)]
        public void FarPartsLeftOut_KeepsWhatJustReaches(double ms)
        {
            DMesh3 plate = sphere(V(0, 0, -1.0), 0.25, 5);
            int[] t = { plate.AppendVertex(V(-1, -1, 0)), plate.AppendVertex(V(1, -1, 0)), plate.AppendVertex(V(0, 1, 0)) };
            plate.AppendTriangle(t[0], t[1], t[2]);
            foreach (bool loose in new[] { false, true }) {
                DMesh3 a = triangle(V(0, 0, loose ? 5 : 1), V(0.25, 0, 6), V(0, 0.25, 6));
                if (loose) a.AppendVertex(V(0, 0, 1));
                foreach (bool swap in new[] { false, true }) {
                    // (down to a distance of exactly ms: the contact is at the end, where the boxes touch)
                    Vector3d[] ea = moved(a, x => x - V(0, 0, 1 - ms)), eb = moved(plate, x => x);
                    var s = swap ? new MeshSweepCollision(plate, eb, a, ea) : new MeshSweepCollision(a, ea, plate, eb);
                    s.Options = new CcdOptions { MinSeparation = ms };
                    Assert.Equal(MeshSweepStatus.Collision, s.Compute());
                    Assert.InRange(s.EarliestTimeOfImpact, 0.999, 1);
                    Assert.Contains(s.Contacts, c => c.Kind == SweepContactKind.VertexTriangle && c.FirstOfMeshA != swap && c.First == (loose ? 3 : 0));
                    // the plate's triangle and the vertex, not the sphere under it
                    Assert.InRange(s.PreparedPrimitives, 2, 40);
                }
            }
        }

        // a small sweeper prepares only what it can meet of a large part, not the part: the memory of a call does not grow with it
        [Fact]
        public void SmallPartAgainstLarge_PreparesLittle()
        {
            DMesh3 a = map(blade(8, 0.025, 0.9), x => x + V(0.24, -0.3, 0)), b = sphere(Vector3d.Zero, 0.2, 29);
            Vector3d[] ea = moved(a, x => x + V(0, 0.25, 0)), eb = moved(b, x => x);
            Assert.True(b.TriangleCount > 9000);
            foreach (bool swap in new[] { false, true }) {
                long bytes = 0;
                for (int k = 0; k < 2; ++k) {
                    var s = swap ? new MeshSweepCollision(b, eb, a, ea) : new MeshSweepCollision(a, ea, b, eb);
                    s.Parallel = false;
                    long before = GC.GetAllocatedBytesForCurrentThread();
                    Assert.Equal(MeshSweepStatus.NoCollision, s.Compute());
                    bytes = GC.GetAllocatedBytesForCurrentThread() - before;
                }
                Assert.True(bytes < 200000, $"{bytes} bytes");       // (all of the part: 9 MB)
            }
        }

        // the blade against the part in every frame; reuse after another way
        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void SmallPartAgainstLarge_Invariance(string name)
        {
            Similarity sim = Similarity.ByName(name);
            DMesh3 a = map(blade(8, 0.03125, 1), x => x + V(0.0625, -0.5, 0)), b = sphere(Vector3d.Zero, 0.25, 9);
            foreach (double way in new[] { 0.125, 0.5 }) {
                MeshSweepCollision run(Func<Vector3d, Vector3d> f, bool leaveOut)
                {
                    DMesh3 fa = map(a, f), fb = map(b, f);
                    var s = new MeshSweepCollision(fa, moved(a, x => f(x + V(0, 0.75, 0))), fb, moved(b, f)) { LeaveOutFar = leaveOut };
                    s.Compute();
                    s.SetEndPositions(moved(a, x => f(x + V(0, way, 0))));
                    s.Compute();
                    return s;
                }
                MeshSweepCollision s0 = run(x => x, true), s1 = run(sim.Apply, true);
                Assert.Equal(way < 0.2 ? MeshSweepStatus.NoCollision : MeshSweepStatus.Collision, s0.Status);
                Assert.Equal(s0.Status, s1.Status);
                assert_same(run(sim.Apply, false), s1, name);
                if (way > 0.2) Assert.InRange(s1.EarliestTimeOfImpact, s0.EarliestTimeOfImpact - 1e-3, s0.EarliestTimeOfImpact + 1e-3);
                if (sim.IsExact) {
                    Assert.Equal(s0.EarliestTimeOfImpact, s1.EarliestTimeOfImpact);
                    Assert.Equal(s0.Contacts.Select(c => (c.Kind, c.First, c.Second, c.Result.TimeOfImpact)), s1.Contacts.Select(c => (c.Kind, c.First, c.Second, c.Result.TimeOfImpact)));
                }
            }
        }

        // the gap at the end is the minimum separation up to rounding: the choice widens its boxes with the outward rounding of
        // StepBoxesMeet, so a contact that the search over everything reports is not left out
        [Fact]
        public void FarPartsLeftOut_GapOfTheSeparationUpToRounding()
        {
            var rnd = new Random(3761);
            int hits = 0;
            for (int round = 0; round < 400; ++round) {
                double z = rnd.NextDouble(), ms = rnd.NextDouble();
                DMesh3 plate = triangle(V(-1, -1, z), V(1, -1, z), V(0, 1, z)), a = triangle(V(0, 0, 0), V(0.25, 0, 1), V(0, 0.25, 1));
                double reach = z + ms;
                for (int k = round % 3; k > 0; --k) reach = ExactInterval.Up(reach);
                Vector3d[] ea = moved(a, x => x + V(0, 0, reach)), eb = moved(plate, x => x);
                a = map(a, x => x + V(0, 0, 3));
                foreach (bool swap in new[] { false, true }) {
                    MeshSweepCollision run(bool leaveOut)
                    {
                        var s = swap ? new MeshSweepCollision(plate, eb, a, ea) : new MeshSweepCollision(a, ea, plate, eb);
                        s.LeaveOutFar = leaveOut;
                        s.Options = new CcdOptions { MinSeparation = ms };
                        s.Compute();
                        return s;
                    }
                    MeshSweepCollision want = run(false);
                    assert_same(want, run(true), $"round {round} swap {swap}");
                    if (want.Status == MeshSweepStatus.Collision) ++hits;
                }
            }
            Assert.True(hits > 400, $"{hits} hits");
        }

        // the padding comes from the bounds of both meshes: beside a very large plate the solver's tolerance is far above the size
        // of the small part, and the pairs within it are contacts, as in the search over all pairs
        [Fact]
        public void Padding_CoversTheLargerMesh()
        {
            DMesh3 a = triangle(V(0, 0, -0.1), V(0.25, 0, 0.1), V(0, 0.25, 0.1)), plates = new DMesh3();
            foreach (double z in new[] { 0, -1.15 }) {      // (the second comes within the separation at t = 0.05)
                int v = plates.AppendVertex(V(-1e6, -1e6, z));
                plates.AppendVertex(V(1e6, -1e6, z));
                plates.AppendVertex(V(0, 1e6, z));
                plates.AppendTriangle(v, v + 1, v + 2);
            }
            Vector3d[] ea = moved(a, x => x - V(0, 0, 1)), eb = moved(plates, x => x);
            foreach (bool swap in new[] { false, true }) {
                MeshSweepCollision run(bool all)
                {
                    var s = swap ? new MeshSweepCollision(plates, eb, a, ea) : new MeshSweepCollision(a, ea, plates, eb);
                    s.Options = new CcdOptions { MinSeparation = 1 };
                    s.CollectAll = all;
                    s.Compute();
                    return s;
                }
                MeshSweepCollision first = run(false);
                Assert.Equal(0.0, first.EarliestNearContactTime);
                Assert.Contains(first.Contacts, c => c.Kind == SweepContactKind.VertexTriangle && c.Second == 1);
                Assert.Equal(run(true).Contacts.Where(c => c.Result.TimeOfImpact <= 0), first.Contacts);
            }
        }

        // an end position that is not a number or out of the solver's range, in either mesh: no answer is given
        [Theory]
        [InlineData(double.NaN)]
        [InlineData(double.PositiveInfinity)]
        [InlineData(1e302)]
        public void BadPositionInEitherMesh_IsInvalidInput(double x)
        {
            DMesh3 a = triangle(V(0, 0, 0), V(1, 0, 0), V(0, 1, 0)), b = triangle(V(0, 0, 1), V(1, 0, 1), V(0, 1, 1));
            Vector3d[] ea = moved(a, p => p), eb = moved(b, p => p);
            eb[1].x = x;
            Assert.Equal(MeshSweepStatus.InvalidInput, new MeshSweepCollision(a, ea, b, eb).Compute());
            Assert.Equal(MeshSweepStatus.InvalidInput, new MeshSweepCollision(b, eb, a, ea).Compute());
        }
    }
}
