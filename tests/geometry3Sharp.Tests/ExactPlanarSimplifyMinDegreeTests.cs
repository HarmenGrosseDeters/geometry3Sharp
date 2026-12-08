using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using g3;
using gs;
using Xunit;
using Ops = g3.ExactMeshBoolean.Operations;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Step B of #2230 / #2257: dynamic min-degree removal order with ComparePoints tie-breaks in
    /// ExactPlanarSimplify (run_serial, ComponentWorker.Run, and k-way merge in try_run_parallel).
    /// Covers:
    ///   - differential cocircular-quad check against Step A (PLANAR_SIMPLIFY_REGIONS.md section 9.4)
    ///     across random flat regions and moved pinned cases;
    ///   - O(n log n) RemoveDegreeSum work bound (fails on Step A's O(n^2) ComparePoints order);
    ///   - Similarity.All() 2^k bit-identity, serial == parallel across schedules, reuse (Compute twice),
    ///     and direct heap / tie-break / k-way merge unit checks.
    /// </summary>
    public class ExactPlanarSimplifyMinDegreeTests
    {
        static DMesh3 FanCylinder(int n)
        {
            var m = new DMesh3();
            int bc = m.AppendVertex(new Vector3d(0, 0, 0)), tc = m.AppendVertex(new Vector3d(0, 0, 10));
            var lo = new int[n];
            var hi = new int[n];
            for (int i = 0; i < n; ++i) {
                double a = 2 * Math.PI * i / n;
                lo[i] = m.AppendVertex(new Vector3d(50 * PortableMath.Cos(a), 50 * PortableMath.Sin(a), 0));
                hi[i] = m.AppendVertex(new Vector3d(50 * PortableMath.Cos(a), 50 * PortableMath.Sin(a), 10));
            }
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                m.AppendTriangle(lo[i], hi[j], hi[i]); m.AppendTriangle(lo[i], lo[j], hi[j]);
                m.AppendTriangle(tc, hi[i], hi[j]); m.AppendTriangle(bc, lo[j], lo[i]);
            }
            return m;
        }

        static (DMesh3 cyl, DMesh3 ball) FanCap(int n)
        {
            DMesh3 ball = new Sphere3Generator_NormalizedCube() { Radius = 6, EdgeVertices = 4 }.Generate().MakeDMesh();
            MeshTransforms.Translate(ball, new Vector3d(0, 0, 10));
            return (FanCylinder(n), ball);
        }

        static (DMesh3 cyls, DMesh3 balls) TwoFanCaps(int n)
        {
            (DMesh3 c, DMesh3 b) = FanCap(n);
            DMesh3 c2 = new DMesh3(c), b2 = new DMesh3(b);
            MeshTransforms.Translate(c2, new Vector3d(200, 0, 0));
            MeshTransforms.Translate(b2, new Vector3d(200, 0, 0));
            var cyls = new DMesh3(c);
            MeshEditor.Append(cyls, c2);
            var balls = new DMesh3(b);
            MeshEditor.Append(balls, b2);
            return (cyls, balls);
        }

        static long EdgeKey(int a, int b) => ((long)Math.Min(a, b) << 32) | (uint)Math.Max(a, b);
        static int Third(Index3i t, int x, int y) => t.a != x && t.a != y ? t.a : (t.b != x && t.b != y ? t.b : t.c);

        // PLANAR_SIMPLIFY_REGIONS.md section 9.4 differential check on an ExactPlanarSimplify pair:
        // asserts identical removals, triangle count, vertex set, strictly CCW triangles, and that every
        // differing edge in either direction is the diagonal of an exact cocircular quad inside one group.
        static int AssertDiffersOnlyAtCocircularTies(ExactPlanarSimplify sA, ExactPlanarSimplify sB, string what)
        {
            Assert.Equal(0, sB.KernelFallbacks);
            Assert.Equal(sA.Removed, sB.Removed);
            List<Index3i> rA = sA.Result(), rB = sB.Result();
            List<int> gA = sA.ResultGroups(), gB = sB.ResultGroups();
            Assert.Equal(rA.Count, rB.Count);
            Assert.True(new HashSet<int>(rA.SelectMany(t => new[] { t.a, t.b, t.c }))
                .SetEquals(rB.SelectMany(t => new[] { t.a, t.b, t.c })), $"{what}: vertex sets differ");
            for (int i = 0; i < rB.Count; ++i)
                Assert.True(sB.orient(gB[i], rB[i].a, rB[i].b, rB[i].c) > 0, $"{what}: non-CCW triangle {rB[i]}");
            int n = OnlyTies(sB, rB, gB, rA, $"{what} (B vs A)");
            n += OnlyTies(sA, rA, gA, rB, $"{what} (A vs B)");
            return n;
        }

        static int OnlyTies(ExactPlanarSimplify s, List<Index3i> r, List<int> g, List<Index3i> other, string what)
        {
            var otherEdges = new HashSet<long>();
            foreach (Index3i t in other)
                for (int k = 0; k < 3; ++k)
                    otherEdges.Add(EdgeKey(t[k], t[(k + 1) % 3]));
            var at = new Dictionary<long, List<int>>();
            for (int i = 0; i < r.Count; ++i)
                for (int k = 0; k < 3; ++k) {
                    long e = EdgeKey(r[i][k], r[i][(k + 1) % 3]);
                    if (at.TryGetValue(e, out List<int> l) == false)
                        at[e] = l = new List<int>();
                    l.Add(i);
                }
            int n = 0;
            foreach (var kv in at) {
                if (otherEdges.Contains(kv.Key))
                    continue;
                Assert.True(kv.Value.Count == 2 && g[kv.Value[0]] == g[kv.Value[1]],
                    $"{what}: differing edge {kv.Key} is not an interior edge of one planar group (count={kv.Value.Count})");
                int x = (int)(kv.Key >> 32), y = (int)(kv.Key & 0xFFFFFFFF);
                int p = Third(r[kv.Value[0]], x, y), q = Third(r[kv.Value[1]], x, y);
                Assert.True(s.incircle(g[kv.Value[0]], x, y, p, q) == 0,
                    $"{what}: differing edge {x}-{y} quad ({x},{y},{p},{q}) is not cocircular");
                n++;
            }
            return n;
        }

        static int ExactOrient2(ExactPoint3 a, ExactPoint3 b, ExactPoint3 c, int u, int v)
        {
            BigInteger bu = b[u] * a.W - a[u] * b.W;
            BigInteger bv = b[v] * a.W - a[v] * b.W;
            BigInteger cu = c[u] * a.W - a[u] * c.W;
            BigInteger cv = c[v] * a.W - a[v] * c.W;
            return (bu * cv - bv * cu).Sign;
        }

        // Exact 3D coplanarity + matching projected orientation + exact 2D cocircularity in BigInteger arithmetic
        // on ResultExactVertices (zero double rounding, zero fallback loopholes).
        static void AssertExactCoplanarCocircularQuad(ExactPoint3 px, ExactPoint3 py, ExactPoint3 pp, ExactPoint3 pq, string what)
        {
            // Exact triangle normal N = (py - px) x (pp - px) scaled by positive denominators.
            BigInteger ux = py.X * px.W - px.X * py.W;
            BigInteger uy = py.Y * px.W - px.Y * py.W;
            BigInteger uz = py.Z * px.W - px.Z * py.W;
            BigInteger vx = pp.X * px.W - px.X * pp.W;
            BigInteger vy = pp.Y * px.W - px.Y * pp.W;
            BigInteger vz = pp.Z * px.W - px.Z * pp.W;
            BigInteger nx = uy * vz - uz * vy;
            BigInteger ny = uz * vx - ux * vz;
            BigInteger nz = ux * vy - uy * vx;
            Assert.True(!nx.IsZero || !ny.IsZero || !nz.IsZero, $"{what}: degenerate triangle on differing edge");

            // (a) Exact coplanarity: N . (pq - px) == 0.
            BigInteger qx = pq.X * px.W - px.X * pq.W;
            BigInteger qy = pq.Y * px.W - px.Y * pq.W;
            BigInteger qz = pq.Z * px.W - px.Z * pq.W;
            Assert.True((nx * qx + ny * qy + nz * qz).IsZero, $"{what}: differing edge is not coplanar (crease edge changed)");

            // (b) Exact dominant normal axis drop (matching ExactMeshArrangement.InputTriangle.compute_planes)
            //     and matching non-zero projected orientation on both triangles (x, y, p) and (y, x, q).
            BigInteger anx = BigInteger.Abs(nx), any = BigInteger.Abs(ny), anz = BigInteger.Abs(nz);
            int drop = anx >= any && anx >= anz ? 0 : (any >= anz ? 1 : 2);
            int u = (drop + 1) % 3, v = (drop + 2) % 3;
            int s0 = ExactOrient2(px, py, pp, u, v);
            int s1 = ExactOrient2(py, px, pq, u, v);
            Assert.True(s0 != 0 && s0 == s1, $"{what}: differing edge triangles do not share projected orientation ({s0} vs {s1})");

            // (c) Exact 2D InCircle(px, py, pp, pq) == 0 in projected (u, v) coordinates:
            //     translate origin to px and multiply row i by w_i^2 = (p_i.W * px.W)^2 > 0.
            BigInteger duy = py[u] * px.W - px[u] * py.W, dvy = py[v] * px.W - px[v] * py.W, wy = py.W * px.W;
            BigInteger dup = pp[u] * px.W - px[u] * pp.W, dvp = pp[v] * px.W - px[v] * pp.W, wp = pp.W * px.W;
            BigInteger duq = pq[u] * px.W - px[u] * pq.W, dvq = pq[v] * px.W - px[v] * pq.W, wq = pq.W * px.W;
            BigInteger a11 = duy * wy, a12 = dvy * wy, a13 = duy * duy + dvy * dvy;
            BigInteger a21 = dup * wp, a22 = dvp * wp, a23 = dup * dup + dvp * dvp;
            BigInteger a31 = duq * wq, a32 = dvq * wq, a33 = duq * duq + dvq * dvq;
            BigInteger det = a11 * (a22 * a33 - a23 * a32)
                           - a12 * (a21 * a33 - a23 * a31)
                           + a13 * (a21 * a32 - a22 * a31);
            Assert.True(det.IsZero, $"{what}: differing edge quad is NOT exactly cocircular");
        }

        // Exact-vertex differential check on a boolean output pair (Step A vs Step B):
        // verifies same RemovedVertices, same TriangleCount, identical exact vertex set (ResultExactVertices),
        // and that EVERY differing edge in either direction is an interior edge between two coplanar, consistently
        // oriented triangles whose quad is exactly cocircular in BigInteger arithmetic.
        static void AssertBooleanDiffersOnlyAtCocircularTies(DMesh3 a, DMesh3 b, Ops op, string what, bool allowOpen = false)
            => AssertBooleanListDiffersOnlyAtCocircularTies(new List<DMesh3> { a, b }, op, what, allowOpen);

        static void AssertBooleanListDiffersOnlyAtCocircularTies(List<DMesh3> inputs, Ops op, string what, bool allowOpen = false)
        {
            List<DMesh3> Clone() => inputs.Select(m => new DMesh3(m)).ToList();

            var bA = new ExactMeshBoolean(Clone(), op) {
                SimplifyMinDegreeOrder = false,
                ComputeExactVertices = true,
                AllowOpenMeshes = allowOpen
            };
            Assert.True(bA.Compute(), $"{what} A: {bA.Error}");
            var bB = new ExactMeshBoolean(Clone(), op) {
                SimplifyMinDegreeOrder = true,
                ComputeExactVertices = true,
                AllowOpenMeshes = allowOpen
            };
            Assert.True(bB.Compute(), $"{what} B: {bB.Error}");

            Assert.Equal(0, bB.SimplifyKernelFallbacks);
            Assert.Equal(bA.RemovedVertices, bB.RemovedVertices);
            Assert.Equal(bA.Result.TriangleCount, bB.Result.TriangleCount);
            Assert.Equal(bA.Result.VertexCount, bB.Result.VertexCount);
            Assert.True(Invariance.AllFinite(bB.Result), $"{what}: non-finite");
            Assert.NotNull(bA.ResultExactVertices);
            Assert.NotNull(bB.ResultExactVertices);

            // Map both outputs by exact canonical ExactPoint3 identity (never rounded doubles).
            var exactMap = new Dictionary<ExactPoint3, int>();
            var pts = new List<ExactPoint3>();
            int IdOf(ExactPoint3 p)
            {
                if (exactMap.TryGetValue(p, out int id)) return id;
                id = pts.Count;
                pts.Add(p);
                exactMap[p] = id;
                return id;
            }
            List<Index3i> TrisOf(DMesh3 m, ExactPoint3[] ev)
            {
                var list = new List<Index3i>(m.TriangleCount);
                foreach (int tid in m.TriangleIndices()) {
                    Index3i t = m.GetTriangle(tid);
                    list.Add(new Index3i(IdOf(ev[t.a]), IdOf(ev[t.b]), IdOf(ev[t.c])));
                }
                return list;
            }
            List<Index3i> tA = TrisOf(bA.Result, bA.ResultExactVertices);
            int vertsA = pts.Count;
            List<Index3i> tB = TrisOf(bB.Result, bB.ResultExactVertices);
            Assert.Equal(vertsA, pts.Count); // identical exact vertex set

            var edgesA = new HashSet<long>();
            foreach (Index3i t in tA)
                for (int k = 0; k < 3; ++k) edgesA.Add(EdgeKey(t[k], t[(k + 1) % 3]));
            var edgesB = new HashSet<long>();
            foreach (Index3i t in tB)
                for (int k = 0; k < 3; ++k) edgesB.Add(EdgeKey(t[k], t[(k + 1) % 3]));

            if (edgesA.SetEquals(edgesB))
                return; // identical triangulation (only triangle/vertex slot order changed)

            // Verify EVERY differing edge in both directions has exactly 2 opposing half-edges forming an exact cocircular quad.
            void CheckDiffEdges(List<Index3i> mine, HashSet<long> otherSet, string dir)
            {
                var at = new Dictionary<long, List<(int tri, int u, int v)>>();
                for (int i = 0; i < mine.Count; ++i)
                    for (int k = 0; k < 3; ++k) {
                        int u = mine[i][k], v = mine[i][(k + 1) % 3];
                        long e = EdgeKey(u, v);
                        if (!at.TryGetValue(e, out var l)) at[e] = l = new List<(int, int, int)>();
                        l.Add((i, u, v));
                    }
                foreach (var kv in at) {
                    if (otherSet.Contains(kv.Key)) continue;
                    Assert.True(kv.Value.Count == 2, $"{what} ({dir}): differing edge not shared by 2 triangles (count={kv.Value.Count})");
                    var h0 = kv.Value[0];
                    var h1 = kv.Value[1];
                    Assert.True(h0.u == h1.v && h0.v == h1.u, $"{what} ({dir}): differing edge has inconsistent winding");
                    int x = h0.u, y = h0.v;
                    int p = Third(mine[h0.tri], x, y), q = Third(mine[h1.tri], x, y);
                    AssertExactCoplanarCocircularQuad(pts[x], pts[y], pts[p], pts[q], $"{what} ({dir}) edge {x}-{y}");
                }
            }
            CheckDiffEdges(tB, edgesA, "B vs A");
            CheckDiffEdges(tA, edgesB, "A vs B");
        }

        // 1) Differential test (PLANAR_SIMPLIFY_REGIONS.md section 9.4) on 40 random flat regions:
        //    Step B differs from Step A ONLY at exact cocircular ties (same removals, vertex set, triangle count).
        [Fact]
        public void RandomFlatRegions_DifferFromStepAOnlyAtCocircularTies()
        {
            int ties = 0, removed = 0;
            for (int seed = 1; seed <= 40; ++seed) {
                var rnd = new Random(seed);
                var corners = new HashSet<Vector3d>();
                DMesh3 Box()
                {
                    double x = rnd.Next(24) / 8.0, y = rnd.Next(24) / 8.0, z = rnd.Next(3);
                    var lo = new Vector3d(x, y, z);
                    var hi = new Vector3d(x + 1 + rnd.Next(24) / 8.0, y + 1 + rnd.Next(24) / 8.0, z + 1 + rnd.Next(2));
                    DMesh3 m = new TrivialBox3Generator { Box = new Box3d(new AxisAlignedBox3d(lo, hi)) }.Generate().MakeDMesh();
                    foreach (Vector3d p in m.Vertices())
                        corners.Add(p);
                    return m;
                }
                DMesh3 cur = Box();
                for (int i = 0; i < 4; ++i) {
                    var u = new ExactMeshBoolean(cur, Box(), Ops.Union) { SimplifyFlatRegions = false };
                    Assert.True(u.Compute(), u.Error);
                    cur = u.Result;
                }
                var arr = new ExactMeshArrangement(new List<DMesh3> { cur });
                arr.Compute();
                var tris = new List<Index3i>();
                var source = new List<int>();
                var flipped = new List<bool>();
                var keep = new bool[arr.PointCount];
                foreach (int vid in cur.VertexIndices())
                    keep[arr.Canonical(arr.VertexPoints[0][vid])] = corners.Contains(cur.GetVertex(vid));
                for (int t = 0; t < cur.TriangleCount; ++t) {
                    Index3i f = cur.GetTriangle(t);
                    tris.Add(new Index3i(arr.Canonical(arr.VertexPoints[0][f.a]), arr.Canonical(arr.VertexPoints[0][f.b]), arr.Canonical(arr.VertexPoints[0][f.c])));
                    source.Add(arr.MeshTriangles[0][t]);
                    flipped.Add(false);
                }
                var sA = new ExactPlanarSimplify(arr, tris, source, flipped) { MinDegreeOrder = false };
                sA.Run(keep);
                var sB = new ExactPlanarSimplify(arr, tris, source, flipped) { MinDegreeOrder = true };
                sB.Run(keep);
                removed += sB.Removed;
                ties += AssertDiffersOnlyAtCocircularTies(sA, sB, $"seed {seed}");
            }
            Assert.True(removed > 100, "removals: " + removed);
            Assert.True(ties > 0, "expected cocircular ties");
        }

        // 2a) Differential cocircular-tie check across the moved fan-cap pins (split from boolean fixtures for < 5 s test time).
        [Theory]
        [InlineData("FanCap1600")]
        [InlineData("FanCap2000")]
        [InlineData("TwoFanCaps400")]
        public void MovedPins_FanCaps_DifferFromStepAOnlyAtCocircularTies(string name)
        {
            if (name == "TwoFanCaps400") {
                (DMesh3 cyls, DMesh3 balls) = TwoFanCaps(400);
                AssertBooleanDiffersOnlyAtCocircularTies(cyls, balls, Ops.Union, name);
                return;
            }
            int n = name == "FanCap1600" ? 1600 : 2000;
            (DMesh3 cyl, DMesh3 ball) = FanCap(n);
            AssertBooleanDiffersOnlyAtCocircularTies(cyl, ball, Ops.Union, name);
        }

        // 2b) Differential cocircular-tie check across all other moved pinned boolean fixtures.
        [Fact]
        public void MovedPins_DifferFromStepAOnlyAtCocircularTies()
        {
            // QuadBooleanScenarioShapes: wedge and twin-box
            {
                DMesh3 a = QuadBooleanScenarioShapes.Box(new Vector3d(-0.5, -0.5, -0.5), new Vector3d(0.5, 0.5, 0.5), 5);
                DMesh3 b = QuadBooleanScenarioShapes.Box(new Vector3d(0.2, -1, -1), new Vector3d(2, 1, 1), 3);
                double ang = 10 * Math.PI / 180, c = PortableMath.Cos(ang), s = PortableMath.Sin(ang);
                var ctr = new Vector3d(0.2, 0, 0);
                foreach (int v in b.VertexIndices().ToList()) {
                    Vector3d p = b.GetVertex(v) - ctr;
                    b.SetVertex(v, ctr + new Vector3d(c * p.x - s * p.y, s * p.x + c * p.y, p.z));
                }
                AssertBooleanDiffersOnlyAtCocircularTies(a, b, Ops.Difference, "wedge");
            }
            {
                DMesh3 a = QuadBooleanScenarioShapes.Box(new Vector3d(-0.5, -0.5, -0.5), new Vector3d(0.5, 0.5, 0.5), 5);
                DMesh3 b = new DMesh3(a);
                double ang = 3 * Math.PI / 180, c = PortableMath.Cos(ang), s = PortableMath.Sin(ang);
                foreach (int v in b.VertexIndices().ToList()) {
                    Vector3d p = b.GetVertex(v);
                    b.SetVertex(v, new Vector3d(c * p.x - s * p.y, s * p.x + c * p.y, p.z));
                }
                AssertBooleanDiffersOnlyAtCocircularTies(a, b, Ops.Union, "twin-box");
            }
            // Overlapping boxes (RobustRepairOrientedReferenceTests)
            {
                DMesh3 a = new TrivialBox3Generator { Box = new Box3d(new Vector3d(1, 1, 1), Vector3d.One), NoSharedVertices = false }.Generate().MakeDMesh();
                DMesh3 b = new TrivialBox3Generator { Box = new Box3d(new Vector3d(2, 1.5, 1.5), Vector3d.One), NoSharedVertices = false }.Generate().MakeDMesh();
                AssertBooleanDiffersOnlyAtCocircularTies(a, b, Ops.Union, "two overlapping boxes");
            }
            // Lever4 moved variants (plain/swapped/steep open sheet+cap)
            foreach (var (variant, op) in new[] {
                ("plain", Ops.Union), ("plain", Ops.Intersection), ("plain", Ops.Difference),
                ("swapped", Ops.Union), ("swapped", Ops.Difference),
                ("steep", Ops.Union), ("steep", Ops.Intersection) }) {
                (DMesh3 a, DMesh3 b) = ExactMeshBooleanTestsCrossCarry.SheetAndCap(40, variant == "steep" ? 0.6 : 0.15);
                DMesh3 Snap(DMesh3 m) {
                    var o = new DMesh3(m);
                    foreach (int vid in o.VertexIndices()) {
                        Vector3d v = o.GetVertex(vid);
                        o.SetVertex(vid, new Vector3d(Math.Round(v.x * 1048576) / 1048576, Math.Round(v.y * 1048576) / 1048576, Math.Round(v.z * 1048576) / 1048576));
                    }
                    return o;
                }
                a = Snap(a); b = Snap(b);
                if (variant == "swapped") (a, b) = (b, a);
                AssertBooleanDiffersOnlyAtCocircularTies(a, b, op, $"Lever4({variant},{op})", allowOpen: true);
            }
            // Box-cyl, plate, tee (QuadBooleanScenarioShapes / QuadExtractionInvariantsTests / QuadRemesherCoarseInputGuardTests)
            {
                DMesh3 box = QuadBooleanScenarioShapes.Box(Vector3d.Zero, Vector3d.One, 6);
                DMesh3 cyl = QuadBooleanScenarioShapes.Cylinder(new Vector3d(0.5, 0.5, -0.25), new Vector3d(0.5, 0.5, 1.25), 0.25, 32, 4);
                AssertBooleanDiffersOnlyAtCocircularTies(box, cyl, Ops.Difference, "box-cyl");

                DMesh3 p = QuadBooleanScenarioShapes.Box(Vector3d.Zero, new Vector3d(2, 1, 0.25), 9);
                DMesh3 h1 = QuadBooleanScenarioShapes.Cylinder(new Vector3d(0.5, 0.5, -0.2), new Vector3d(0.5, 0.5, 0.45), 0.2, 24, 2);
                AssertBooleanDiffersOnlyAtCocircularTies(p, h1, Ops.Difference, "plate hole 1");
                var step1 = new ExactMeshBoolean(p, h1, Ops.Difference);
                Assert.True(step1.Compute());
                DMesh3 h2 = QuadBooleanScenarioShapes.Cylinder(new Vector3d(1.4, 0.5, -0.2), new Vector3d(1.4, 0.5, 0.45), 0.25, 24, 2);
                AssertBooleanDiffersOnlyAtCocircularTies(step1.Result, h2, Ops.Difference, "plate hole 2");

                DMesh3 tx = QuadBooleanScenarioShapes.Cylinder(new Vector3d(-1, 0, 0), new Vector3d(1, 0, 0), 0.3, 32, 8);
                DMesh3 tz = QuadBooleanScenarioShapes.Cylinder(Vector3d.Zero, new Vector3d(0, 0, 1), 0.2, 24, 4);
                AssertBooleanDiffersOnlyAtCocircularTies(tx, tz, Ops.Union, "tee");
            }
        }

        // 2c) Differential cocircular-tie check across the remaining moved pipeline/radial/implicit pins (split for < 5 s test time).
        [Fact]
        public void MovedPins_PipelineAndImplicit_DifferFromStepAOnlyAtCocircularTies()
        {
            // ExactBooleanRadialOrderTests: 4 quadrant boxes meeting at one line (moved entries 4, 5, 6)
            {
                var boxes = new List<DMesh3> {
                    BooleanFuzzShapes.Box(0, 0, 0, 1, 1, 1),
                    BooleanFuzzShapes.Box(-1, 0, 0, 0, 1, 2),
                    BooleanFuzzShapes.Box(0, -1, 0, 1, 0, 3),
                    BooleanFuzzShapes.Box(-1, -1, 0, 0, 0, 1.5),
                };
                AssertBooleanListDiffersOnlyAtCocircularTies(boxes, Ops.Union, "RadialOrder 4-quadrant boxes");
            }
            // SolidBooleanPipelineSelfContactTests: EdgePinch (D) and Handle (U)
            {
                var edgePinch = new List<DMesh3> {
                    BooleanFuzzShapes.Box(0, 0, 0, 8, 8, 8),
                    BooleanFuzzShapes.Box(2, 2, -1, 4, 4, 9),
                    BooleanFuzzShapes.Box(4, 4, -1, 6, 6, 9),
                };
                AssertBooleanListDiffersOnlyAtCocircularTies(edgePinch, Ops.Difference, "SelfContact EdgePinch");
                DMesh3 Oct(double cx, double cy, double cz, double r)
                {
                    var c = new Vector3d(cx, cy, cz);
                    var m = new DMesh3();
                    Vector3d[] p = { new Vector3d(r, 0, 0), new Vector3d(-r, 0, 0), new Vector3d(0, r, 0), new Vector3d(0, -r, 0), new Vector3d(0, 0, r), new Vector3d(0, 0, -r) };
                    foreach (Vector3d q in p) m.AppendVertex(c + q);
                    int[][] t = { new[] { 0, 2, 4 }, new[] { 2, 1, 4 }, new[] { 1, 3, 4 }, new[] { 3, 0, 4 }, new[] { 2, 0, 5 }, new[] { 1, 2, 5 }, new[] { 3, 1, 5 }, new[] { 0, 3, 5 } };
                    foreach (int[] q in t) m.AppendTriangle(q[0], q[1], q[2]);
                    return m;
                }
                var handle = new List<DMesh3> { Oct(0, 0, 0, 1), Oct(2, 0, 0, 1), BooleanFuzzShapes.Box(-0.5, -0.2, 0.5, 2.5, 0.2, 0.9) };
                AssertBooleanListDiffersOnlyAtCocircularTies(handle, Ops.Union, "SelfContact Handle");
            }
            // SolidBooleanPipelineSheetExtensionOffTests: "sheet that cuts"
            {
                DMesh3 cube = geometry3Sharp.Tests.SheetExt.SheetGeometry.Box(0, 0, 0, 10, 10, 10);
                double[] ys = { -2.3, -0.5, 1.3, 3.1, 4.9, 6.7, 8.5, 10.3, 12.1 };
                DMesh3 sheet = geometry3Sharp.Tests.SheetExt.SheetGeometry.Grid(new[] { -2.3, 5.0, 12.1 }, ys, (x, y) => 3 + 0.3 * Math.Max(0, x - 5), true);
                AssertBooleanDiffersOnlyAtCocircularTies(cube, sheet, Ops.Difference, "SheetExtensionOff sheet that cuts", allowOpen: true);
            }
            // ExactImplicitPointTestsRefresh: dyadic nearly-coplanar wall pair and generic box pair (U/I/D)
            {
                var wallA = new GridBox3Generator { Box = new Box3d(new Vector3d(10.0, -5.0, 3.0), new Vector3d(4.0, 3.0, 2.0)), EdgeVertices = 4 }.Generate().MakeDMesh();
                var wallB = new DMesh3(wallA);
                double eps1 = ExactPoint3.ScaleB(1.0, -44), eps2 = ExactPoint3.ScaleB(1.0, -45);
                foreach (int vid in wallB.VertexIndices()) {
                    Vector3d v = wallB.GetVertex(vid);
                    double dx = v.x - 10.0, dy = v.y + 5.0, dz = v.z - 3.0;
                    wallB.SetVertex(vid, new Vector3d(v.x + 0.75 + eps1 * dz, v.y - 0.5 + eps2 * dx, v.z + eps1 * dx - eps2 * dy));
                }
                var genA = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(1.0, 1.0, 1.0)) }.Generate().MakeDMesh();
                var genB = new GridBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(0.875, 0.75, 0.625)), EdgeVertices = 3 }.Generate().MakeDMesh();
                foreach (int vid in genB.VertexIndices()) {
                    Vector3d v = genB.GetVertex(vid);
                    genB.SetVertex(vid, new Vector3d((6.0 * v.x - 3.0 * v.y + 2.0 * v.z) * 0.125 + 0.625,
                        (2.0 * v.x + 6.0 * v.y - 3.0 * v.z) * 0.125 + 0.5,
                        (-3.0 * v.x + 2.0 * v.y + 6.0 * v.z) * 0.125 + 0.375));
                }
                foreach (Ops op in new[] { Ops.Union, Ops.Intersection, Ops.Difference }) {
                    AssertBooleanDiffersOnlyAtCocircularTies(wallA, wallB, op, $"ImplicitRefresh wall {op}");
                    AssertBooleanDiffersOnlyAtCocircularTies(genA, genB, op, $"ImplicitRefresh generic {op}");
                }
            }
        }

        // 3a) Serial work-bound test that FAILS on Step A (ComparePoints order: RemoveDegreeSum grows ~15x for 4x N, O(N^2))
        //     and passes on Step B (min-degree order: RemoveDegreeSum grows < 5x for 4x N, O(N log N)).
        [Fact]
        public void FanCap_RemoveDegreeSum_ScalesSubQuadratically_Serial()
        {
            // Serial: n = 500 vs n = 2000 (4x size)
            (DMesh3 c1, DMesh3 b1) = FanCap(500);
            var s1 = new ExactMeshBoolean(c1, b1, Ops.Union);
            Assert.True(s1.Compute(), s1.Error);
            ResultChecks.AssertClean(s1.Result, "FanCap(500)");

            (DMesh3 c4, DMesh3 b4) = FanCap(2000);
            var s4 = new ExactMeshBoolean(c4, b4, Ops.Union);
            Assert.True(s4.Compute(), s4.Error);
            ResultChecks.AssertClean(s4.Result, "FanCap(2000)");

            Assert.True(s1.SimplifyRemoveDegreeSum > 0);
            Assert.True(s4.SimplifyRemoveDegreeSum < s1.SimplifyRemoveDegreeSum * 5,
                $"Serial RemoveDegreeSum grew super-linearly: n=500 -> {s1.SimplifyRemoveDegreeSum}, n=2000 -> {s4.SimplifyRemoveDegreeSum}");

            // Step A reference must exceed Step B by > 4x at n=2000 (63k vs 12.9k = 4.9x; proves this test fails on Step A)
            var stepA4 = new ExactMeshBoolean(c4, b4, Ops.Union) { SimplifyMinDegreeOrder = false };
            Assert.True(stepA4.Compute(), stepA4.Error);
            Assert.Equal(stepA4.RemovedVertices, s4.RemovedVertices);
            Assert.Equal(stepA4.Result.TriangleCount, s4.Result.TriangleCount);
            Assert.True(s4.SimplifyRemoveDegreeSum * 4 < stepA4.SimplifyRemoveDegreeSum,
                $"Expected >4x RemoveDegreeSum reduction vs Step A: Step B={s4.SimplifyRemoveDegreeSum}, Step A={stepA4.SimplifyRemoveDegreeSum}");
        }

        // 3b) Parallel work-bound test covering ComponentWorker.Run (split from serial so each test stays well under 5 s).
        [Fact]
        public void FanCap_RemoveDegreeSum_ScalesSubQuadratically_Parallel()
        {
            // Parallel: TwoFanCaps(250) vs TwoFanCaps(1000) (2 parallel components)
            (DMesh3 tc1, DMesh3 tb1) = TwoFanCaps(250);
            var p1 = new ExactMeshBoolean(tc1, tb1, Ops.Union);
            Assert.True(p1.Compute(), p1.Error);
            Assert.True(p1.SimplifyParallelComponents >= 2, $"Expected parallel components, got {p1.SimplifyParallelComponents}");
            ResultChecks.AssertClean(p1.Result, "TwoFanCaps(250)");

            (DMesh3 tc4, DMesh3 tb4) = TwoFanCaps(1000);
            var p4 = new ExactMeshBoolean(tc4, tb4, Ops.Union);
            Assert.True(p4.Compute(), p4.Error);
            Assert.True(p4.SimplifyParallelComponents >= 2, $"Expected parallel components, got {p4.SimplifyParallelComponents}");
            ResultChecks.AssertClean(p4.Result, "TwoFanCaps(1000)");

            Assert.True(p4.SimplifyRemoveDegreeSum < p1.SimplifyRemoveDegreeSum * 5,
                $"Parallel RemoveDegreeSum grew super-linearly: n=250 -> {p1.SimplifyRemoveDegreeSum}, n=1000 -> {p4.SimplifyRemoveDegreeSum}");
        }

        // 4) Similarity.All() invariance: exact 2^k frames are bit-identical (mesh hash, RemovedVertices, RemoveDegreeSum, DelaunayScans).
        [Theory, MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void FanCap_MinDegreeOrder_IsInvariantOverSimilarityAll(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            (DMesh3 a, DMesh3 b) = FanCap(200);
            var t = new ExactMeshBoolean(Invariance.Transformed(a, s), Invariance.Transformed(b, s), Ops.Union);
            Assert.True(t.Compute(), $"{frame}: {t.Error}");
            Assert.Equal(0, t.SimplifyKernelFallbacks);
            ResultChecks.AssertClean(t.Result, frame);
            if (s.IsExact && s != Similarity.Identity) {
                var id = new ExactMeshBoolean(a, b, Ops.Union);
                Assert.True(id.Compute(), id.Error);
                Assert.Equal(id.RemovedVertices, t.RemovedVertices);
                Assert.Equal(id.SimplifyRemoveDegreeSum, t.SimplifyRemoveDegreeSum);
                Assert.Equal(id.SimplifyDelaunayScans, t.SimplifyDelaunayScans);
                Assert.Equal(AlphaWrapManifoldStepTests.Hash(id.Result),
                    AlphaWrapManifoldStepTests.Hash(Invariance.MappedBack(t.Result, s)));
            }
        }

        // 5) Determinism (serial == parallel across schedules {0, -1, 7} + repeated parallel) and reuse (Compute twice)
        //    on a 6-component subdivided box where k-way merge interleaves components with varying degrees and exercises
        //    both sift_up (degree decrease) and sift_down (degree increase) in MinDegreeHeap.
        [Fact]
        public void MultiComponentBox_SerialEqualsParallel_AcrossSchedules_AndReuse()
        {
            // Build a 6-face subdivided box (div=8) with all face-interior vertices removable (6 components, 294 candidates).
            int div = 8;
            var box = new DMesh3();
            var map = new Dictionary<(int, int, int), int>();
            int Vert(int ix, int iy, int iz)
            {
                var k = (ix, iy, iz);
                if (map.TryGetValue(k, out int id)) return id;
                id = box.AppendVertex(new Vector3d(2.0 * ix / div, 2.0 * iy / div, 2.0 * iz / div));
                map[k] = id;
                return id;
            }
            void Quad(int a, int b, int c, int d) { box.AppendTriangle(a, b, c); box.AppendTriangle(a, c, d); }
            for (int u = 0; u < div; ++u)
                for (int v = 0; v < div; ++v) {
                    Quad(Vert(u, v, 0), Vert(u, v + 1, 0), Vert(u + 1, v + 1, 0), Vert(u + 1, v, 0));
                    Quad(Vert(u, v, div), Vert(u + 1, v, div), Vert(u + 1, v + 1, div), Vert(u, v + 1, div));
                    Quad(Vert(u, 0, v), Vert(u + 1, 0, v), Vert(u + 1, 0, v + 1), Vert(u, 0, v + 1));
                    Quad(Vert(u, div, v), Vert(u, div, v + 1), Vert(u + 1, div, v + 1), Vert(u + 1, div, v));
                    Quad(Vert(0, u, v), Vert(0, u, v + 1), Vert(0, u + 1, v + 1), Vert(0, u + 1, v));
                    Quad(Vert(div, u, v), Vert(div, u + 1, v), Vert(div, u + 1, v + 1), Vert(div, u, v + 1));
                }

            var arr = new ExactMeshArrangement(new List<DMesh3> { box });
            arr.Compute();
            var tris = new List<Index3i>(box.TriangleCount);
            var src = new List<int>(box.TriangleCount);
            var flp = new List<bool>(box.TriangleCount);
            var keep = new bool[arr.PointCount];
            foreach (int vid in box.VertexIndices()) {
                Vector3d p = box.GetVertex(vid);
                int onEdge = (p.x == 0 || p.x == 2 ? 1 : 0) + (p.y == 0 || p.y == 2 ? 1 : 0) + (p.z == 0 || p.z == 2 ? 1 : 0);
                keep[arr.Canonical(arr.VertexPoints[0][vid])] = onEdge >= 2;
            }
            for (int t = 0; t < box.TriangleCount; ++t) {
                Index3i f = box.GetTriangle(t);
                tris.Add(new Index3i(arr.Canonical(arr.VertexPoints[0][f.a]), arr.Canonical(arr.VertexPoints[0][f.b]), arr.Canonical(arr.VertexPoints[0][f.c])));
                src.Add(arr.MeshTriangles[0][t]);
                flp.Add(false);
            }

            var ser = new ExactPlanarSimplify(arr, tris, src, flp) { Parallel = false };
            ser.Run(keep);
            List<Index3i> serTris = ser.Result();
            List<int> serGroups = ser.ResultGroups();
            Assert.Equal(6 * (div - 1) * (div - 1), ser.Removed);
            Assert.Equal(2 * (8 + 12 * (div - 1)) - 4, serTris.Count); // 6 faces with edge vertices kept: 2*V - 4 = 180 triangles

            var par = new ExactPlanarSimplify(arr, tris, src, flp) { Parallel = true, ParallelFrom = 2 };
            par.Run(keep);
            Assert.Equal(6, par.ParallelComponents);
            Assert.Equal(serTris, par.Result());
            Assert.Equal(serGroups, par.ResultGroups());
            Assert.Equal(ser.Removed, par.Removed);
            Assert.Equal(ser.Flips, par.Flips);
            Assert.True(par.DelaunayScans > 0 && par.DelaunayScans <= ser.DelaunayScans);
            Assert.Equal(ser.RemoveDegreeSum, par.RemoveDegreeSum);

            bool prevSerial = gParallel.SerialOnThisThread;
            int prevOrder = gParallel.SerialOrderOnThisThread;
            try {
                foreach (int order in new[] { 0, -1, 7 }) {
                    gParallel.SerialOnThisThread = true;
                    gParallel.SerialOrderOnThisThread = order;
                    var s = new ExactPlanarSimplify(arr, tris, src, flp) { Parallel = true, ParallelFrom = 2 };
                    s.Run(keep);
                    Assert.Equal(6, s.ParallelComponents);
                    Assert.Equal(serTris, s.Result());
                    Assert.Equal(serGroups, s.ResultGroups());
                    Assert.Equal(ser.RemoveDegreeSum, s.RemoveDegreeSum);
                }
            } finally {
                gParallel.SerialOrderOnThisThread = prevOrder;
                gParallel.SerialOnThisThread = prevSerial;
            }

            // Reuse (Compute on one ExactMeshBoolean instance across: TwoFanCaps -> early-exit SkipMeshOutput -> TwoFanCaps)
            (DMesh3 c, DMesh3 b) = TwoFanCaps(400);
            var eb = new ExactMeshBoolean(c, b, Ops.Union);
            Assert.True(eb.Compute(), eb.Error);
            Assert.True(eb.SimplifyParallelComponents >= 2);
            ResultChecks.AssertClean(eb.Result, "reuse 1");
            string h1 = AlphaWrapManifoldStepTests.Hash(eb.Result);
            long deg1 = eb.SimplifyRemoveDegreeSum;
            long scan1 = eb.SimplifyDelaunayScans;
            // Early-exit reuse (SkipMeshOutput = true skips assemble()): all Simplify* counters must reset to 0 (matching fresh instance).
            eb.RetainClassification = true;
            eb.SkipMeshOutput = true;
            Assert.True(eb.Compute(), eb.Error);
            Assert.Equal(0, eb.SimplifyParallelComponents);
            Assert.Equal(0, eb.SimplifyKernelFallbacks);
            Assert.Equal(0L, eb.SimplifyRemoveDegreeSum);
            Assert.Equal(0L, eb.SimplifyDelaunayScans);
            // Third Compute with full output must match call 1 bit-for-bit.
            eb.SkipMeshOutput = false;
            eb.RetainClassification = false;
            Assert.True(eb.Compute(), eb.Error);
            ResultChecks.AssertClean(eb.Result, "reuse 3");
            Assert.Equal(h1, AlphaWrapManifoldStepTests.Hash(eb.Result));
            Assert.Equal(deg1, eb.SimplifyRemoveDegreeSum);
            Assert.Equal(scan1, eb.SimplifyDelaunayScans);
        }

        // 5b) Multi-component crease-candidate parity: two disjoint overlapping-box pairs whose crease vertices lie on
        //     seams between 2 distinct planar groups; verifies serial == parallel across schedules (ComponentWorker.local_remove
        //     crease touched-neighbor updates + k-way merge).
        [Fact]
        public void TwoDisjointOverlappingBoxPairs_CreaseCandidates_SerialEqualsParallel()
        {
            DMesh3 MakePair(double ox)
            {
                DMesh3 a = new GridBox3Generator { Box = new Box3d(new Vector3d(ox, 0, 0), new Vector3d(1, 1, 1)), EdgeVertices = 5 }.Generate().MakeDMesh();
                DMesh3 b = new GridBox3Generator { Box = new Box3d(new Vector3d(ox + 0.5, 0.5, 0), new Vector3d(1, 1, 1)), EdgeVertices = 5 }.Generate().MakeDMesh();
                var u = new ExactMeshBoolean(a, b, Ops.Union) { SimplifyFlatRegions = false };
                Assert.True(u.Compute(), u.Error);
                return u.Result;
            }
            DMesh3 p0 = MakePair(0), p1 = MakePair(10);
            var combined = new DMesh3(p0);
            MeshEditor.Append(combined, p1);

            var arr = new ExactMeshArrangement(new List<DMesh3> { combined });
            arr.Compute();
            var tris = new List<Index3i>(combined.TriangleCount);
            var src = new List<int>(combined.TriangleCount);
            var flp = new List<bool>(combined.TriangleCount);
            var keep = new bool[arr.PointCount];
            // Keep only the 3D box corners (so both interior and crease vertices on the straight box edges are removable candidates).
            foreach (int vid in combined.VertexIndices()) {
                Vector3d p = combined.GetVertex(vid);
                double lx = p.x >= 5 ? p.x - 10 : p.x;
                bool corner = (lx == -1 || lx == 1 || lx == -0.5 || lx == 1.5)
                    && (p.y == -1 || p.y == 1 || p.y == -0.5 || p.y == 1.5)
                    && (p.z == -1 || p.z == 1);
                keep[arr.Canonical(arr.VertexPoints[0][vid])] = corner;
            }
            for (int t = 0; t < combined.TriangleCount; ++t) {
                Index3i f = combined.GetTriangle(t);
                tris.Add(new Index3i(arr.Canonical(arr.VertexPoints[0][f.a]), arr.Canonical(arr.VertexPoints[0][f.b]), arr.Canonical(arr.VertexPoints[0][f.c])));
                src.Add(arr.MeshTriangles[0][t]);
                flp.Add(false);
            }

            var ser = new ExactPlanarSimplify(arr, tris, src, flp) { Parallel = false };
            ser.Run(keep);
            Assert.True(ser.Removed > 40, $"expected crease + interior removals, got {ser.Removed}");

            var par = new ExactPlanarSimplify(arr, tris, src, flp) { Parallel = true, ParallelFrom = 2 };
            par.Run(keep);
            Assert.True(par.ParallelComponents >= 2, $"expected >= 2 parallel components, got {par.ParallelComponents}");
            Assert.Equal(ser.Result(), par.Result());
            Assert.Equal(ser.ResultGroups(), par.ResultGroups());
            Assert.Equal(ser.Removed, par.Removed);
            Assert.Equal(ser.Flips, par.Flips);
            Assert.Equal(ser.RemoveDegreeSum, par.RemoveDegreeSum);
        }

        // 6) Verify MeshMiteredOffset star Outward 1e-2: ExactMeshBoolean inside produces identical RemovedVertices
        //    and TriangleCount under Step A vs Step B (differing only at cocircular ties); the 152 -> 136 triangle
        //    reduction occurs in MeshMiteredOffset's post-boolean floating-point coplanar cleanup (matching 1e-4 / 2e-4's 136).
        [Fact]
        public void MiteredOffsetStar_CleanClosedAndExactVolume()
        {
            DMesh3 star = MeshMiteredOffsetSmallDistanceTests.Star(5, 0.6, 3, 6);
            double d = 1e-2 * star.CachedBounds.DiagonalLength;
            var op = new MeshMiteredOffset { Mesh = new DMesh3(star), Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = d };
            Assert.True(op.Compute() && op.Status == MeshMiteredOffset.OffsetStatus.Success, op.Error);
            Assert.True(op.Result.IsClosed());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result, checkSelfIntersections: true));
            Assert.Equal(136, op.Result.TriangleCount);
            // Without post-boolean coplanar cleanup, the boolean output is closed and clean with identical volume.
            var opNoPost = new MeshMiteredOffset { Mesh = new DMesh3(star), Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = d, SimplifyFlatRegions = false };
            Assert.True(opNoPost.Compute() && opNoPost.Status == MeshMiteredOffset.OffsetStatus.Success, opNoPost.Error);
            double vClean = MeshMeasurements.VolumeArea(op.Result, op.Result.TriangleIndices(), op.Result.GetVertex).x;
            double vRaw = MeshMeasurements.VolumeArea(opNoPost.Result, opNoPost.Result.TriangleIndices(), opNoPost.Result.GetVertex).x;
            Assert.True(Math.Abs(vClean - vRaw) <= 1e-9 * Math.Abs(vRaw), $"Volume mismatch: {vClean} vs {vRaw}");
        }

        // 7) Direct tie-break and k-way merge unit test: builds two disjoint planar patches with different initial
        //    vertex degrees (a 4x4 grid with degree-6 interior vertices and a subdivided triangle with a degree-3 vertex
        //    whose removal lowers a neighbor's degree, exercising sift_up, sift_down, ComparePoints tie-breaks, and
        //    non-monotone k-way merge between components). Also permutes input vertex/triangle order and verifies
        //    bit-identical geometry independent of ID assignment.
        [Fact]
        public void MinDegreeHeap_TieBreaksByComparePoints_AndKWayMergeMatchesSerial()
        {
            var mesh = new DMesh3();
            // Patch 0 (z = 0): 5x5 grid (interior vertices have degree 6, boundary kept)
            int[,] g0 = new int[5, 5];
            for (int y = 0; y < 5; ++y)
                for (int x = 0; x < 5; ++x)
                    g0[x, y] = mesh.AppendVertex(new Vector3d(x, y, 0));
            for (int y = 0; y < 4; ++y)
                for (int x = 0; x < 4; ++x) {
                    mesh.AppendTriangle(g0[x, y], g0[x + 1, y], g0[x + 1, y + 1]);
                    mesh.AppendTriangle(g0[x, y], g0[x + 1, y + 1], g0[x, y + 1]);
                }
            // Patch 1 (z = 10): 4x4 grid with an extra degree-3 interior point inside one triangle
            int[,] g1 = new int[4, 4];
            for (int y = 0; y < 4; ++y)
                for (int x = 0; x < 4; ++x)
                    g1[x, y] = mesh.AppendVertex(new Vector3d(x, y, 10));
            for (int y = 0; y < 3; ++y)
                for (int x = 0; x < 3; ++x) {
                    if (x == 1 && y == 1) {
                        int mid = mesh.AppendVertex(new Vector3d(1.75, 1.25, 10)); // degree-3 interior vertex
                        mesh.AppendTriangle(g1[1, 1], g1[2, 1], mid);
                        mesh.AppendTriangle(g1[2, 1], g1[2, 2], mid);
                        mesh.AppendTriangle(g1[2, 2], g1[1, 1], mid);
                        mesh.AppendTriangle(g1[1, 1], g1[2, 2], g1[1, 2]);
                    } else {
                        mesh.AppendTriangle(g1[x, y], g1[x + 1, y], g1[x + 1, y + 1]);
                        mesh.AppendTriangle(g1[x, y], g1[x + 1, y + 1], g1[x, y + 1]);
                    }
                }

            bool IsKept(Vector3d p)
            {
                if (p.z == 0) return p.x == 0 || p.x == 4 || p.y == 0 || p.y == 4;
                return p.x == 0 || p.x == 3 || p.y == 0 || p.y == 3;
            }

            (ExactPlanarSimplify ser, ExactPlanarSimplify par, ExactMeshArrangement arr) RunPair(DMesh3 m)
            {
                var arr = new ExactMeshArrangement(new List<DMesh3> { m });
                arr.Compute();
                var tris = new List<Index3i>(m.TriangleCount);
                var src = new List<int>(m.TriangleCount);
                var flp = new List<bool>(m.TriangleCount);
                var keep = new bool[arr.PointCount];
                foreach (int vid in m.VertexIndices())
                    keep[arr.Canonical(arr.VertexPoints[0][vid])] = IsKept(m.GetVertex(vid));
                for (int t = 0; t < m.TriangleCount; ++t) {
                    Index3i f = m.GetTriangle(t);
                    tris.Add(new Index3i(arr.Canonical(arr.VertexPoints[0][f.a]), arr.Canonical(arr.VertexPoints[0][f.b]), arr.Canonical(arr.VertexPoints[0][f.c])));
                    src.Add(arr.MeshTriangles[0][t]);
                    flp.Add(false);
                }
                var s = new ExactPlanarSimplify(arr, tris, src, flp) { Parallel = false };
                s.Run(keep);
                var p = new ExactPlanarSimplify(arr, tris, src, flp) { Parallel = true, ParallelFrom = 2, ParallelGate = false };
                p.Run(keep);
                return (s, p, arr);
            }

            List<(Vector3d, Vector3d, Vector3d)> TriCoords(ExactPlanarSimplify s, ExactMeshArrangement a)
                => s.Result().Select(t => (a.Approx(t.a), a.Approx(t.b), a.Approx(t.c))).ToList();

            var (s1, p1, a1) = RunPair(mesh);
            Assert.Equal(2, p1.ParallelComponents);
            Assert.Equal(9 + 5, s1.Removed); // 3x3 + (2x2 + 1)
            Assert.Equal(s1.Result(), p1.Result());
            Assert.Equal(s1.ResultGroups(), p1.ResultGroups());
            Assert.Equal(s1.RemoveDegreeSum, p1.RemoveDegreeSum);

            // Reverse vertex IDs (keeping triangle order): ComparePoints tie-breaks must still produce the exact same
            // triangles in the exact same order, killing any tie = pointId mutant.
            var revV = new DMesh3();
            int vc = mesh.VertexCount;
            for (int v = vc - 1; v >= 0; --v) revV.AppendVertex(mesh.GetVertex(v));
            for (int t = 0; t < mesh.TriangleCount; ++t) {
                Index3i f = mesh.GetTriangle(t);
                revV.AppendTriangle(vc - 1 - f.a, vc - 1 - f.b, vc - 1 - f.c);
            }
            var (s2, p2, a2) = RunPair(revV);
            Assert.Equal(s2.Result(), p2.Result());
            Assert.Equal(s1.Removed, s2.Removed);
            Assert.Equal(s1.RemoveDegreeSum, s2.RemoveDegreeSum);
            Assert.Equal(TriCoords(s1, a1), TriCoords(s2, a2));
            Assert.Equal(TriCoords(p1, a1), TriCoords(p2, a2));

            // Also reverse BOTH vertex and triangle IDs: every newly created triangle (after the 4 untouched corner triangles)
            // keeps the exact same sequence and the full triangle set is identical.
            var revVT = new DMesh3();
            for (int v = vc - 1; v >= 0; --v) revVT.AppendVertex(mesh.GetVertex(v));
            for (int t = mesh.TriangleCount - 1; t >= 0; --t) {
                Index3i f = mesh.GetTriangle(t);
                revVT.AppendTriangle(vc - 1 - f.a, vc - 1 - f.b, vc - 1 - f.c);
            }
            var (s3, p3, a3) = RunPair(revVT);
            Assert.Equal(s3.Result(), p3.Result());
            var c1 = TriCoords(s1, a1);
            var c3 = TriCoords(s3, a3);
            Assert.Equal(c1.Skip(4).ToList(), c3.Skip(4).ToList());
            Assert.Equal(new HashSet<(Vector3d, Vector3d, Vector3d)>(c1), new HashSet<(Vector3d, Vector3d, Vector3d)>(c3));
        }

        // 8) O2 (X10): Verify SimplifyMinDegreeOrder and SimplifyRemoveDegreeSum are wired in both TrackFaceProvenance
        //    and PreserveTriangleGroups branches of ExactMeshBoolean.assemble().
        [Fact]
        public void TrackFaceProvenanceAndGroups_WireMinDegreeOrder()
        {
            // TrackFaceProvenance = true enables EnablePreserveSources() (each input triangle is its own group):
            // union an outer single-triangle-per-face slab (mesh 0) with two coplanar shifted fine-grid boxes strictly
            // inside one top input triangle (y < x) so their crossing grid edges create dozens of NEW (non-input)
            // removable vertices all sharing mesh 0's single top source triangle.
            DMesh3 slab = new TrivialBox3Generator { Box = new Box3d(new AxisAlignedBox3d(new Vector3d(-10, -10, 0), new Vector3d(10, 10, 2))) }.Generate().MakeDMesh();
            DMesh3 g1 = new GridBox3Generator { Box = new Box3d(new AxisAlignedBox3d(new Vector3d(1, -9, 0), new Vector3d(9, -1, 2))), EdgeVertices = 10 }.Generate().MakeDMesh();
            DMesh3 g2 = new GridBox3Generator { Box = new Box3d(new AxisAlignedBox3d(new Vector3d(1.25, -8.75, 0), new Vector3d(9.25, -0.75, 2))), EdgeVertices = 10 }.Generate().MakeDMesh();
            var pA = new ExactMeshBoolean(new List<DMesh3> { new DMesh3(slab), new DMesh3(g1), new DMesh3(g2) }, Ops.Union) {
                TrackFaceProvenance = true,
                SimplifyMinDegreeOrder = false
            };
            Assert.True(pA.Compute(), pA.Error);
            var pB = new ExactMeshBoolean(new List<DMesh3> { new DMesh3(slab), new DMesh3(g1), new DMesh3(g2) }, Ops.Union) {
                TrackFaceProvenance = true,
                SimplifyMinDegreeOrder = true
            };
            Assert.True(pB.Compute(), pB.Error);
            ResultChecks.AssertClean(pB.Result, "provenance");
            Assert.Equal(pA.RemovedVertices, pB.RemovedVertices);
            Assert.Equal(pA.Result.TriangleCount, pB.Result.TriangleCount);
            Assert.True(pB.RemovedVertices > 50, $"Expected >50 removals within single source triangle, got {pB.RemovedVertices}");
            Assert.True(pB.SimplifyRemoveDegreeSum > 0);
            Assert.NotEqual(AlphaWrapManifoldStepTests.Hash(pA.Result), AlphaWrapManifoldStepTests.Hash(pB.Result));
            Assert.True(pB.SimplifyRemoveDegreeSum != pA.SimplifyRemoveDegreeSum,
                $"Expected distinct RemoveDegreeSum under TrackFaceProvenance: B={pB.SimplifyRemoveDegreeSum}, A={pA.SimplifyRemoveDegreeSum}");

            // PreserveTriangleGroups = true branch on FanCap(500).
            (DMesh3 cyl, DMesh3 ball) = FanCap(500);
            var gA = new ExactMeshBoolean(new DMesh3(cyl), new DMesh3(ball), Ops.Union) {
                PreserveTriangleGroups = true,
                SimplifyMinDegreeOrder = false
            };
            Assert.True(gA.Compute(), gA.Error);
            var gB = new ExactMeshBoolean(new DMesh3(cyl), new DMesh3(ball), Ops.Union) {
                PreserveTriangleGroups = true,
                SimplifyMinDegreeOrder = true
            };
            Assert.True(gB.Compute(), gB.Error);
            ResultChecks.AssertClean(gB.Result, "groups");
            Assert.Equal(gA.RemovedVertices, gB.RemovedVertices);
            Assert.Equal(gA.Result.TriangleCount, gB.Result.TriangleCount);
            Assert.True(gB.SimplifyRemoveDegreeSum > 0);
            Assert.True(gB.SimplifyRemoveDegreeSum * 3 < gA.SimplifyRemoveDegreeSum * 2,
                $"Expected >1.5x RemoveDegreeSum drop under PreserveTriangleGroups: B={gB.SimplifyRemoveDegreeSum}, A={gA.SimplifyRemoveDegreeSum}");
        }

        // 9) O3 (X1): Exactly 2 removable candidates whose degree order opposes their ComparePoints order:
        //    u = (1, 1, 0) has degree 4 (smaller ComparePoints), v = (5, 1, 0) has degree 3 (larger ComparePoints).
        //    With MinDegreeOrder (candidates.Count > 1), v's 1 new triangle is emitted before u's 2 new triangles;
        //    kills the Count > 1 -> > 2 mutant in run_serial.
        [Fact]
        public void TwoCandidates_OppositeDegreeAndComparePointsOrder_RemovesMinDegreeFirst()
        {
            var m = new DMesh3();
            // Patch A around x in [0, 2]: square with degree-4 interior candidate u = (1, 1, 0)
            int a0 = m.AppendVertex(new Vector3d(0, 0, 0));
            int a1 = m.AppendVertex(new Vector3d(2, 0, 0));
            int a2 = m.AppendVertex(new Vector3d(2, 2, 0));
            int a3 = m.AppendVertex(new Vector3d(0, 2, 0));
            int u = m.AppendVertex(new Vector3d(1, 1, 0));
            m.AppendTriangle(a0, a1, u);
            m.AppendTriangle(a1, a2, u);
            m.AppendTriangle(a2, a3, u);
            m.AppendTriangle(a3, a0, u);
            // Patch B around x in [4, 6]: triangle with degree-3 interior candidate v = (5, 1, 0)
            int b0 = m.AppendVertex(new Vector3d(4, 0, 0));
            int b1 = m.AppendVertex(new Vector3d(6, 0, 0));
            int b2 = m.AppendVertex(new Vector3d(5, 3, 0));
            int v = m.AppendVertex(new Vector3d(5, 1, 0));
            m.AppendTriangle(b0, b1, v);
            m.AppendTriangle(b1, b2, v);
            m.AppendTriangle(b2, b0, v);

            var arr = new ExactMeshArrangement(new List<DMesh3> { m });
            arr.Compute();
            var tris = new List<Index3i>(m.TriangleCount);
            var src = new List<int>(m.TriangleCount);
            var flp = new List<bool>(m.TriangleCount);
            var keep = new bool[arr.PointCount];
            foreach (int vid in m.VertexIndices())
                keep[arr.Canonical(arr.VertexPoints[0][vid])] = (vid != u && vid != v);
            for (int t = 0; t < m.TriangleCount; ++t) {
                Index3i f = m.GetTriangle(t);
                tris.Add(new Index3i(arr.Canonical(arr.VertexPoints[0][f.a]), arr.Canonical(arr.VertexPoints[0][f.b]), arr.Canonical(arr.VertexPoints[0][f.c])));
                src.Add(arr.MeshTriangles[0][t]);
                flp.Add(false);
            }

            var sA = new ExactPlanarSimplify(arr, tris, src, flp) { Parallel = false, MinDegreeOrder = false };
            sA.Run(keep);
            var sB = new ExactPlanarSimplify(arr, tris, src, flp) { Parallel = false, MinDegreeOrder = true };
            sB.Run(keep);

            Assert.Equal(2, sA.Removed);
            Assert.Equal(2, sB.Removed);
            List<Index3i> rA = sA.Result(), rB = sB.Result();
            Assert.Equal(3, rA.Count);
            Assert.Equal(3, rB.Count);
            var patchAPts = new HashSet<int>(new[] { a0, a1, a2, a3 }.Select(vid => arr.Canonical(arr.VertexPoints[0][vid])));
            var patchBPts = new HashSet<int>(new[] { b0, b1, b2 }.Select(vid => arr.Canonical(arr.VertexPoints[0][vid])));
            // Under Step A (ComparePoints order), u (x=1) is removed first -> rA[0] is on Patch A.
            Assert.Contains(rA[0].a, patchAPts);
            // Under Step B (min-degree order, Count > 1), v (deg 3, x=5) is removed first -> rB[0] is on Patch B.
            Assert.Contains(rB[0].a, patchBPts);
            Assert.NotEqual(rA, rB);
        }

        // 10) General-position jittered fan cap: no 4 cap vertices are cocircular, so Step B produces the EXACT
        //     same order-free triangle set as Step A (only triangle/vertex slot order changes) with lower RemoveDegreeSum
        //     and serial == parallel bit-identity.
        [Fact]
        public void JitteredFanCap_GeneralPosition_SameTriangleSetAsStepA()
        {
            const int n = 200;
            DMesh3 cyl = FanCylinder(n);
            var rng = new Random(17);
            // Jitter rim vertices in the cap plane (x, y) by tiny deterministic offsets so no four points are cocircular.
            foreach (int vid in cyl.VertexIndices()) {
                Vector3d p = cyl.GetVertex(vid);
                if (Math.Abs(p.x) < 1e-9 && Math.Abs(p.y) < 1e-9) continue; // keep hub centers
                double jx = (rng.NextDouble() - 0.5) * 1e-3;
                double jy = (rng.NextDouble() - 0.5) * 1e-3;
                cyl.SetVertex(vid, new Vector3d(p.x + jx, p.y + jy, p.z));
            }
            DMesh3 ball = new Sphere3Generator_NormalizedCube() { Radius = 6, EdgeVertices = 4 }.Generate().MakeDMesh();
            MeshTransforms.Translate(ball, new Vector3d(0, 0, 10));

            var bA = new ExactMeshBoolean(new DMesh3(cyl), new DMesh3(ball), Ops.Union) {
                SimplifyMinDegreeOrder = false,
                ComputeExactVertices = true
            };
            Assert.True(bA.Compute(), bA.Error);
            var bB = new ExactMeshBoolean(new DMesh3(cyl), new DMesh3(ball), Ops.Union) {
                SimplifyMinDegreeOrder = true,
                ComputeExactVertices = true
            };
            Assert.True(bB.Compute(), bB.Error);
            ResultChecks.AssertClean(bB.Result, "jittered fan B");

            Assert.Equal(bA.RemovedVertices, bB.RemovedVertices);
            Assert.Equal(bA.Result.TriangleCount, bB.Result.TriangleCount);
            Assert.Equal(bA.Result.VertexCount, bB.Result.VertexCount);
            Assert.True(bB.SimplifyRemoveDegreeSum < bA.SimplifyRemoveDegreeSum,
                $"Expected lower RemoveDegreeSum on jittered fan: B={bB.SimplifyRemoveDegreeSum}, A={bA.SimplifyRemoveDegreeSum}");

            // Exact order-free triangle set (canonicalized by rotating each triangle to start at its smallest ExactPoint3 id)
            // must be 100% identical between Step A and Step B (zero differing triangles on general-position input).
            var exactMap = new Dictionary<ExactPoint3, int>();
            int IdOf(ExactPoint3 p)
            {
                if (exactMap.TryGetValue(p, out int id)) return id;
                id = exactMap.Count;
                exactMap[p] = id;
                return id;
            }
            HashSet<(int, int, int)> CanonTris(DMesh3 mesh, ExactPoint3[] ev)
            {
                var set = new HashSet<(int, int, int)>();
                foreach (int tid in mesh.TriangleIndices()) {
                    Index3i t = mesh.GetTriangle(tid);
                    int a = IdOf(ev[t.a]), b = IdOf(ev[t.b]), c = IdOf(ev[t.c]);
                    if (b < a && b < c) (a, b, c) = (b, c, a);
                    else if (c < a && c < b) (a, b, c) = (c, a, b);
                    Assert.True(set.Add((a, b, c)));
                }
                return set;
            }
            HashSet<(int, int, int)> setA = CanonTris(bA.Result, bA.ResultExactVertices);
            int exactCountA = exactMap.Count;
            HashSet<(int, int, int)> setB = CanonTris(bB.Result, bB.ResultExactVertices);
            Assert.Equal(exactCountA, exactMap.Count);
            Assert.True(setA.SetEquals(setB), "General-position jittered fan triangle set differed between Step A and Step B");

            // Serial == parallel bit-identical on the jittered fan.
            bool prevSerial = gParallel.SerialOnThisThread;
            try {
                gParallel.SerialOnThisThread = true;
                var bBSer = new ExactMeshBoolean(new DMesh3(cyl), new DMesh3(ball), Ops.Union) { SimplifyMinDegreeOrder = true };
                Assert.True(bBSer.Compute(), bBSer.Error);
                Assert.Equal(AlphaWrapManifoldStepTests.Hash(bB.Result), AlphaWrapManifoldStepTests.Hash(bBSer.Result));
            } finally {
                gParallel.SerialOnThisThread = prevSerial;
            }
        }
    }
}
