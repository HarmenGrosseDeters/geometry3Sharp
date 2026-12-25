using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;
using Fan = geometry3Sharp.Tests.ExactPlanarSimplifyEarClipTests.Fan;
using Ops = g3.ExactMeshBoolean.Operations;

namespace geometry3Sharp.Tests
{
    // V2 of lever S2 (docs/internal/design/PLANAR_SIMPLIFY_REGIONS.md section 9): the hole of a removed point is triangulated by kernel ears
    // (spoke flips from the point) instead of ear clipping; the local Lawson pass follows as before. The cases of the
    // proof: whole stars, half stars (a point on a straight edge between two regions), the end state of a quadrilateral with the
    // point on a diagonal (both diagonals at the centre of a square; the diagonal of the reflex point), link points collinear with
    // the point or with each other, and the stars the precondition refuses (then ear_clip runs, counted in KernelFallbacks).
    public class ExactPlanarSimplifyKernelEarsTests
    {
        static Fan MakeFan(Vector2d hub, IList<Vector2d> ring) => new Fan(hub, ring);

        static List<int> Poly(Fan f, params int[] ringIndices) => ringIndices.Select(i => f.Ring[i]).ToList();

        static double Cross(Fan f, int a, int b, int c)
        {
            // integer coordinates below 2^20: the double cross product is exact
            Vector3d pa = f.Arr.Approx(a), pb = f.Arr.Approx(b), pc = f.Arr.Approx(c);
            return (pb.x - pa.x) * (pc.y - pa.y) - (pb.y - pa.y) * (pc.x - pa.x);
        }

        // add is a triangulation of the polygon poly (closed by poly[m-1] - poly[0]): m - 2 triangles, all strictly counter-clockwise
        // (exact), every polygon edge used once in its direction, every other edge used once in each direction, and twice the area
        // of the triangles equal to twice the polygon's (exact on integer coordinates)
        static void AssertTriangulation(Fan f, List<int> poly, List<Index3i> add)
        {
            int m = poly.Count;
            Assert.Equal(m - 2, add.Count);
            var directed = new Dictionary<(int, int), int>();
            double area = 0;
            foreach (Index3i t in add) {
                Assert.True(f.Simplify.orient(f.Group, t.a, t.b, t.c) > 0, $"triangle {t} not strictly counter-clockwise");
                area += Cross(f, t.a, t.b, t.c);
                for (int k = 0; k < 3; ++k) {
                    var e = (t[k], t[(k + 1) % 3]);
                    directed[e] = directed.TryGetValue(e, out int n) ? n + 1 : 1;
                }
            }
            var boundary = new HashSet<(int, int)>();
            for (int k = 0; k < m; ++k) {
                var e = (poly[k], poly[(k + 1) % m]);
                boundary.Add(e);
                Assert.True(directed.TryGetValue(e, out int n) && n == 1, $"polygon edge {e} used {n} times");
                Assert.False(directed.ContainsKey((e.Item2, e.Item1)), $"polygon edge {e} used backwards");
            }
            foreach (var kv in directed) {
                Assert.Equal(1, kv.Value);
                if (boundary.Contains(kv.Key) == false)
                    Assert.True(directed.ContainsKey((kv.Key.Item2, kv.Key.Item1)), $"inner edge {kv.Key} has no twin");
            }
            double polyArea = 0;
            for (int k = 1; k + 1 < m; ++k)
                polyArea += Cross(f, poly[0], poly[k], poly[k + 1]);
            Assert.Equal(polyArea, area);
        }

        // a random star around (0, 0): integer points at increasing angles, every gap below pi (checked exactly), radii 1 to 40
        static List<Vector2d> RandomRing(Random rnd, int m, double turn)
        {
            while (true) {
                var angles = Enumerable.Range(0, m).Select(_ => rnd.NextDouble() * turn).OrderBy(a => a).ToList();
                var pts = angles.Select(a => {
                    double r = 1 + rnd.Next(40);
                    return new Vector2d(Math.Round(r * Math.Cos(a) * 4), Math.Round(r * Math.Sin(a) * 4));
                }).ToList();
                bool ok = pts.All(p => p.x != 0 || p.y != 0);
                int pairs = turn > 4 ? m : m - 1;
                for (int k = 0; k < pairs && ok; ++k) {
                    Vector2d a = pts[k], b = pts[(k + 1) % m];
                    ok = a.x * b.y - a.y * b.x > 0;
                }
                if (ok && turn > 4) {
                    // one turn: no point at or past the start's direction after the first step from the right to the left side
                    int crossings = 0;
                    for (int k = 1; k < m; ++k) {
                        double s0 = pts[0].x * pts[k - 1].y - pts[0].y * pts[k - 1].x, s1 = pts[0].x * pts[k].y - pts[0].y * pts[k].x;
                        if (s0 < 0 && s1 >= 0) crossings++;
                    }
                    ok = crossings == 0;
                }
                if (ok)
                    return pts;
            }
        }

        [Fact]
        public void RandomWholeStars_AreTriangulated_WithoutFallback()
        {
            var rnd = new Random(20261207);
            for (int it = 0; it < 150; ++it) {
                int m = 3 + rnd.Next(38);
                Fan f = MakeFan(Vector2d.Zero, RandomRing(rnd, m, 2 * Math.PI));
                var poly = f.Ring.ToList();
                var add = new List<Index3i>();
                Assert.True(f.Simplify.kernel_ears(f.Group, f.Hub, poly, false, add), $"case {it}, m = {m}");
                AssertTriangulation(f, poly, add);
            }
        }

        // a half star: the hub on the straight edge from (-R, 0) to (R', 0), the upper link a random chain; the full fan of the helper
        // closes below with three points (only the upper polygon is passed, half = true)
        [Fact]
        public void RandomHalfStars_EndWithTwoTrianglesPerSide_AndAreTriangulated()
        {
            var rnd = new Random(7);
            for (int it = 0; it < 150; ++it) {
                int inner = 1 + rnd.Next(30);
                var upper = RandomRing(rnd, inner, Math.PI).Where(p => p.y > 0).ToList();
                if (upper.Count == 0)
                    continue;
                var ring = new List<Vector2d> { new Vector2d(4 * (1 + rnd.Next(30)), 0) };
                ring.AddRange(upper);
                ring.Add(new Vector2d(-4 * (1 + rnd.Next(30)), 0));
                int m = ring.Count;
                ring.Add(new Vector2d(-20, -20));
                ring.Add(new Vector2d(0, -30));
                ring.Add(new Vector2d(20, -20));
                Fan f = MakeFan(Vector2d.Zero, ring);
                var poly = f.Ring.Take(m).ToList();
                var add = new List<Index3i>();
                Assert.True(f.Simplify.kernel_ears(f.Group, f.Hub, poly, true, add), $"case {it}, m = {m}");
                AssertTriangulation(f, poly, add);
            }
        }

        // the centre of a square: both diagonals hold the hub, no ear (each chord holds it); the end state takes the diagonal of the
        // first two remaining points in link order, r0 - r2
        [Fact]
        public void SquareCentre_TakesTheDiagonalOfTheFirstPoint()
        {
            Fan f = MakeFan(Vector2d.Zero, new[] { new Vector2d(4, 0), new Vector2d(0, 4), new Vector2d(-4, 0), new Vector2d(0, -4) });
            List<int> poly = Poly(f, 0, 1, 2, 3);
            var add = new List<Index3i>();
            Assert.True(f.Simplify.kernel_ears(f.Group, f.Hub, poly, false, add));
            Assert.Equal(new[] { new Index3i(poly[0], poly[1], poly[2]), new Index3i(poly[2], poly[3], poly[0]) }, add);
        }

        // a quadrilateral with a reflex point (-1, 0) and the hub on its only diagonal, to (4, 0): no ear (the reflex point turns
        // right, the others' chord holds the hub or lies on its side); the end state takes that diagonal
        [Fact]
        public void ReflexQuad_HubOnTheReflexDiagonal_TakesThatDiagonal()
        {
            Fan f = MakeFan(Vector2d.Zero, new[] { new Vector2d(-1, 0), new Vector2d(-4, -4), new Vector2d(4, 0), new Vector2d(-4, 4) });
            List<int> poly = Poly(f, 0, 1, 2, 3);
            var add = new List<Index3i>();
            Assert.True(f.Simplify.kernel_ears(f.Group, f.Hub, poly, false, add));
            Assert.Equal(new[] { new Index3i(poly[0], poly[1], poly[2]), new Index3i(poly[2], poly[3], poly[0]) }, add);
            AssertTriangulation(f, poly, add);
            // the same with the hub on the other diagonal of the link order (start at the second point): r1 - r3
            List<int> rotated = Poly(f, 1, 2, 3, 0);
            add.Clear();
            Assert.True(f.Simplify.kernel_ears(f.Group, f.Hub, rotated, false, add));
            Assert.Equal(new[] { new Index3i(rotated[1], rotated[2], rotated[3]), new Index3i(rotated[3], rotated[0], rotated[1]) }, add);
        }

        // a square with its edge midpoints: three collinear link points at each midpoint (no ear there), every point collinear with
        // the hub and the opposite one (chords through the hub); the lemma still gives ears until the end state
        [Fact]
        public void CollinearLinkPoints_AndPointsCollinearWithTheHub_AreTriangulated()
        {
            var ring = new[] { new Vector2d(2, 0), new Vector2d(2, 2), new Vector2d(0, 2), new Vector2d(-2, 2),
                new Vector2d(-2, 0), new Vector2d(-2, -2), new Vector2d(0, -2), new Vector2d(2, -2) };
            Fan f = MakeFan(Vector2d.Zero, ring);
            for (int start = 0; start < ring.Length; ++start) {
                List<int> poly = Enumerable.Range(0, ring.Length).Select(k => f.Ring[(start + k) % ring.Length]).ToList();
                var add = new List<Index3i>();
                Assert.True(f.Simplify.kernel_ears(f.Group, f.Hub, poly, false, add), $"start {start}");
                AssertTriangulation(f, poly, add);
            }
        }

        // the precondition (section 9.1) refuses: the hub on a link edge (a star triangle of zero area), a link that turns twice, a
        // half star whose closing edge does not hold the hub, and one whose last point lies on the ray of the first
        [Fact]
        public void ThePrecondition_RefusesWhatTheProofDoesNotCover()
        {
            var ring = Enumerable.Range(0, 12).Select(k => new Vector2d(Math.Round(40 * Math.Cos(k * Math.PI / 6)), Math.Round(40 * Math.Sin(k * Math.PI / 6)))).ToArray();
            Fan f = MakeFan(Vector2d.Zero, ring);
            var add = new List<Index3i>();
            // ring[0] = (40, 0), ring[6] = (-40, 0): the triangle (hub, ring[6], ring[0]) has zero area
            Assert.False(f.Simplify.kernel_ears(f.Group, f.Hub, Poly(f, 0, 2, 4, 6), false, add));
            // even points, then odd points: every step turns left by less than pi, the link turns twice around the hub
            Assert.False(f.Simplify.kernel_ears(f.Group, f.Hub, Poly(f, 0, 2, 4, 6, 8, 10, 1, 3, 5, 7, 9, 11), false, add));
            // half star from (40, 0) to ring[5]: ring[5] is not on the line of the closing edge through the hub
            Assert.False(f.Simplify.kernel_ears(f.Group, f.Hub, Poly(f, 0, 1, 2, 3, 4, 5), true, add));
            // half star from ring[0] around to ring[0]'s ray: the inner point ring[7] lies right of the line hub - ring[0]
            Assert.False(f.Simplify.kernel_ears(f.Group, f.Hub, Poly(f, 0, 2, 4, 7, 6), true, add));
            Assert.Empty(add);
            // the whole star itself is fine
            Assert.True(f.Simplify.kernel_ears(f.Group, f.Hub, f.Ring.ToList(), false, add));
        }

        // a triangulated integer grid in z = 0 (-4..4): any of its points can be the hub and any the link of kernel_ears, also
        // several on one ray from the hub, which no star of one fan has
        sealed class Grid
        {
            public readonly ExactMeshArrangement Arr;
            public readonly ExactPlanarSimplify Simplify;
            public readonly int Group;
            readonly Dictionary<(int, int), int> ids = new Dictionary<(int, int), int>();

            public Grid()
            {
                var m = new DMesh3();
                var vid = new Dictionary<(int, int), int>();
                for (int x = -4; x <= 4; ++x)
                    for (int y = -4; y <= 4; ++y)
                        vid[(x, y)] = m.AppendVertex(new Vector3d(x, y, 0));
                for (int x = -4; x < 4; ++x)
                    for (int y = -4; y < 4; ++y) {
                        m.AppendTriangle(vid[(x, y)], vid[(x + 1, y)], vid[(x + 1, y + 1)]);
                        m.AppendTriangle(vid[(x, y)], vid[(x + 1, y + 1)], vid[(x, y + 1)]);
                    }
                Arr = new ExactMeshArrangement(new List<DMesh3> { m });
                Arr.Compute();
                foreach (var kv in vid)
                    ids[kv.Key] = Arr.Canonical(Arr.VertexPoints[0][kv.Value]);
                var tris = new List<Index3i>();
                var source = new List<int>();
                var flipped = new List<bool>();
                for (int t = 0; t < m.TriangleCount; ++t) {
                    Index3i f = m.GetTriangle(t);
                    tris.Add(new Index3i(Arr.Canonical(Arr.VertexPoints[0][f.a]), Arr.Canonical(Arr.VertexPoints[0][f.b]), Arr.Canonical(Arr.VertexPoints[0][f.c])));
                    source.Add(Arr.MeshTriangles[0][t]);
                    flipped.Add(false);
                }
                Simplify = new ExactPlanarSimplify(Arr, tris, source, flipped);
                Group = Simplify.group_of(0);
            }

            public int this[int x, int y] => ids[(x, y)];
            public List<int> Poly(params (int x, int y)[] pts) => pts.Select(p => ids[(p.x, p.y)]).ToList();
        }

        // a link that turns twice around the hub (0, 0), every step left by less than pi, and that crosses the ray of its first point
        // (2, 0) exactly at a point of that ray, (3, 0): no step goes from the right side of the line to the left side, so only the test
        // for a point on the start ray refuses it
        [Fact]
        public void ThePrecondition_RefusesASecondTurnThroughAPointOnTheStartRay()
        {
            var g = new Grid();
            List<int> poly = g.Poly((2, 0), (1, 1), (0, 2), (-1, 1), (-2, 0), (-1, -1), (0, -2), (1, -1),
                (3, 0), (2, 2), (0, 3), (-2, 2), (-3, 0), (-2, -2), (0, -3), (2, -2));
            for (int k = 0; k < poly.Count; ++k)
                Assert.True(g.Simplify.orient(g.Group, g[0, 0], poly[k], poly[(k + 1) % poly.Count]) > 0, $"step {k}");
            // (refused by the precondition, before any ear: nothing added. Without that test the loop clips ears of the double turn)
            var refused = new List<Index3i>();
            Assert.False(g.Simplify.kernel_ears(g.Group, g[0, 0], poly, false, refused));
            Assert.Empty(refused);
            // one turn through the same points is a star: taken
            var add = new List<Index3i>();
            List<int> once = g.Poly((2, 0), (2, 2), (0, 3), (-2, 2), (-3, 0), (-2, -2), (0, -3), (2, -2));
            Assert.True(g.Simplify.kernel_ears(g.Group, g[0, 0], once, false, add));
            Assert.Equal(once.Count - 2, add.Count);
        }

        // the order of the queue is part of the result: a clipped point's previous neighbour is retested before its next one. On this
        // irregular 13-point star with an off-centre hub that order decides the last two ears, so the reverse order of the two enqueues
        // gives another triangulation (and the triangle order, and so the ids, are what everything downstream reads)
        [Fact]
        public void KernelEars_OffCentreHub_AddsThePinnedTrianglesInThePinnedOrder()
        {
            var g = new Grid();
            List<int> ring = g.Poly((4, -1), (4, 2), (2, 3), (1, 4), (-1, 3), (-3, 3), (-4, 1), (-3, -1), (-4, -3), (-1, -2), (0, -4),
                (2, -3), (3, -3));
            var add = new List<Index3i>();
            Assert.True(g.Simplify.kernel_ears(g.Group, g[-1, -1], ring, false, add));
            Assert.Equal(ring.Count - 2, add.Count);
            string P(int id) { Vector3d q = g.Arr.Approx(id); return $"{q.x},{q.y}"; }
            string got = string.Join(" ", add.Select(t => $"({P(t.a)} {P(t.b)} {P(t.c)})"));
            Assert.Equal(
                "(3,-3 4,-1 4,2) (3,-3 4,2 2,3) (3,-3 2,3 1,4) (3,-3 1,4 -1,3) (3,-3 -1,3 -3,3) (3,-3 -3,3 -4,1) (-3,-1 -4,-3 -1,-2) " +
                "(-1,-2 0,-4 2,-3) (-1,-2 2,-3 3,-3) (-4,1 -3,-1 -1,-2) (-4,1 -1,-2 3,-3)", got);
        }

        // the run on one fan: the kernel ears, no fallback, the cavity pass, and a result that is the ear clip's up to cocircular ties
        // (no ear test: the kernel ears need none)
        [Fact]
        public void Run_OnARegularFan_UsesNoFallback()
        {
            var ring = Enumerable.Range(0, 12).Select(k => new Vector2d(Math.Round(40 * Math.Cos(k * Math.PI / 6)), Math.Round(40 * Math.Sin(k * Math.PI / 6)))).ToArray();
            Fan f = MakeFan(new Vector2d(1, 2), ring);
            f.Simplify.Run(f.Keep());
            Assert.Equal(1, f.Simplify.Removed);
            Assert.Equal(0, f.Simplify.KernelFallbacks);
            Assert.Equal(10, f.Simplify.Result().Count);
            Assert.Equal(0, f.Simplify.EarTests);
        }

        // the fallback of hole_clip: a star the precondition refuses (a valid arrangement has none: a zero-area triangle has no plane, and
        // the link of a planar star turns once) is triangulated by ear_clip, with the triangles of ear_clip and nothing of kernel_ears left
        // in add, and counted; a star that kernel_ears takes is not counted and gets no ear test
        [Fact]
        public void HoleClip_FallsBackToTheEarClip_WhereThePreconditionFails()
        {
            Fan f = MakeFan(Vector2d.Zero, new[] { new Vector2d(4, 0), new Vector2d(4, 4), new Vector2d(0, 4), new Vector2d(-4, 4),
                new Vector2d(-4, 0), new Vector2d(-4, -4), new Vector2d(0, -4), new Vector2d(4, -4) });
            long tests = 0, exact = 0, fallbacks = 0;
            // a half star whose closing edge (0, -4) - (4, 0) does not hold the hub: a convex polygon, which ear_clip triangulates
            List<int> poly = Poly(f, 0, 1, 2, 3, 4, 5, 6);
            var add = new List<Index3i> { new Index3i(-1, -2, -3) };
            Assert.True(f.Simplify.hole_clip(f.Group, f.Hub, poly, true, add, ref tests, ref exact, ref fallbacks));
            Assert.Equal(1, fallbacks);
            Assert.True(tests > 0);
            var reference = new List<Index3i> { new Index3i(-1, -2, -3) };
            Assert.True(f.Simplify.ear_clip(f.Group, Poly(f, 0, 1, 2, 3, 4, 5, 6), reference));
            Assert.Equal(reference, add);
            // the whole star: kernel ears, no fallback, no ear test
            tests = 0;
            add.Clear();
            Assert.True(f.Simplify.hole_clip(f.Group, f.Hub, f.Ring.ToList(), false, add, ref tests, ref exact, ref fallbacks));
            Assert.Equal(1, fallbacks);
            Assert.Equal(0, tests);
            AssertTriangulation(f, f.Ring.ToList(), add);
            // a side of two points (one triangle on a side of a crease point): refused, nothing added, not counted
            add.Clear();
            Assert.False(f.Simplify.hole_clip(f.Group, f.Hub, Poly(f, 0, 1), true, add, ref tests, ref exact, ref fallbacks));
            Assert.Empty(add);
            Assert.Equal(1, fallbacks);
            // KernelEars off: ear_clip, not counted
            f.Simplify.KernelEars = false;
            add.Clear();
            Assert.True(f.Simplify.hole_clip(f.Group, f.Hub, f.Ring.ToList(), false, add, ref tests, ref exact, ref fallbacks));
            Assert.Equal(1, fallbacks);
            Assert.True(tests > 0);
        }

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

        // the fan cap (#2257): no fallback, the same removals and a clean result as the ear clip (SimplifyKernelEars = false), and
        // fewer exact ear tests (none on the kernel path)
        [Fact]
        public void FanCap_NoFallback_SameRemovalsAsTheEarClip()
        {
            DMesh3 ball = new Sphere3Generator_NormalizedCube() { Radius = 6, EdgeVertices = 4 }.Generate().MakeDMesh();
            MeshTransforms.Translate(ball, new Vector3d(0, 0, 10));
            var v2 = new ExactMeshBoolean(FanCylinder(1600), ball, Ops.Union);
            Assert.True(v2.Compute(), v2.Error);
            Assert.Equal(0, v2.SimplifyKernelFallbacks);
            ResultChecks.AssertClean(v2.Result, "fan cap V2");
            var ear = new ExactMeshBoolean(FanCylinder(1600), ball, Ops.Union) { SimplifyKernelEars = false };
            Assert.True(ear.Compute(), ear.Error);
            Assert.Equal(ear.RemovedVertices, v2.RemovedVertices);
            Assert.Equal(ear.Result.TriangleCount, v2.Result.TriangleCount);
            Assert.Equal(ear.Result.VertexCount, v2.Result.VertexCount);
        }

        // boxes on a grid, unioned in turn: the faces overlap and are split, the new points are removed. A case with many removals in
        // several flat regions and creases (parallel components above ParallelFrom)
        internal static (DMesh3 a, DMesh3 b) Boxes(int seed)
        {
            var rnd = new Random(seed);
            DMesh3 Box() {
                int x = rnd.Next(4), y = rnd.Next(4), z = rnd.Next(3);
                var g = new TrivialBox3Generator { Box = new Box3d(new AxisAlignedBox3d(new Vector3d(x, y, z), new Vector3d(x + 2 + rnd.Next(3), y + 2 + rnd.Next(3), z + 1 + rnd.Next(2)))), NoSharedVertices = false };
                return g.Generate().MakeDMesh();
            }
            DMesh3 cur = Box();
            for (int i = 0; i < 3; ++i) {
                var u = new ExactMeshBoolean(cur, Box(), Ops.Union);
                Assert.True(u.Compute(), u.Error);
                cur = u.Result;
            }
            return (cur, Box());
        }

        // the box unions: no fallback, and the result is what the library promises where the exact solid touches itself (boxes on the
        // grid meet along edges: contacts), with the same removals as the ear clip
        [Fact]
        public void BoxUnions_NoFallback_SameRemovalsAsTheEarClip()
        {
            for (int seed = 1; seed <= 6; ++seed) {
                (DMesh3 a, DMesh3 b) = Boxes(seed);
                var p = new ExactMeshBoolean(a, b, Ops.Union);
                Assert.True(p.Compute(), p.Error);
                Assert.Equal(0, p.SimplifyKernelFallbacks);
                ResultChecks.AssertCleanExceptContacts(p.Result, $"seed {seed}");
                var e = new ExactMeshBoolean(a, b, Ops.Union) { SimplifyKernelEars = false };
                Assert.True(e.Compute(), e.Error);
                Assert.Equal(e.RemovedVertices, p.RemovedVertices);
                Assert.Equal(e.Result.TriangleCount, p.Result.TriangleCount);
            }
        }

        static (DMesh3 cyl, DMesh3 ball) FanCap(int n)
        {
            DMesh3 ball = new Sphere3Generator_NormalizedCube() { Radius = 6, EdgeVertices = 4 }.Generate().MakeDMesh();
            MeshTransforms.Translate(ball, new Vector3d(0, 0, 10));
            return (FanCylinder(n), ball);
        }

        // two fan caps far apart, a ball on each top hub: two components of removals (one fan cap is one component)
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

        // determinism (the simplification's components run in parallel above ParallelFrom) and reuse, on two fan caps of 400 wedges
        [Fact]
        public void FanCaps_ComputeTwice_SerialOrdersEqualParallel()
        {
            (DMesh3 a, DMesh3 b) = TwoFanCaps(400);
            var p = new ExactMeshBoolean(a, b, Ops.Union);
            Assert.True(p.Compute(), p.Error);
            Assert.True(p.SimplifyParallelComponents > 1, "the parallel path ran: " + p.SimplifyParallelComponents + " components, removed " + p.RemovedVertices);
            Assert.Equal(0, p.SimplifyKernelFallbacks);
            ResultChecks.AssertClean(p.Result);
            string h = AlphaWrapManifoldStepTests.Hash(p.Result);
            Assert.True(p.Compute(), p.Error);
            Assert.Equal(h, AlphaWrapManifoldStepTests.Hash(p.Result));
            for (int run = 0; run < 2; ++run) {
                var r = new ExactMeshBoolean(a, b, Ops.Union);
                Assert.True(r.Compute(), r.Error);
                Assert.Equal(h, AlphaWrapManifoldStepTests.Hash(r.Result));
            }
            bool prevSerial = gParallel.SerialOnThisThread;
            int prevOrder = gParallel.SerialOrderOnThisThread;
            try {
                foreach (int order in new[] { 0, -1, 7 }) {
                    gParallel.SerialOnThisThread = true;
                    gParallel.SerialOrderOnThisThread = order;
                    var s = new ExactMeshBoolean(a, b, Ops.Union);
                    Assert.True(s.Compute(), s.Error);
                    Assert.Equal(h, AlphaWrapManifoldStepTests.Hash(s.Result));
                }
            } finally {
                gParallel.SerialOrderOnThisThread = prevOrder;
                gParallel.SerialOnThisThread = prevSerial;
            }
        }

        [Theory, MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void FanCap_IsInvariantUnderTheExactSimilarities(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            (DMesh3 a, DMesh3 b) = FanCap(200);
            var t = new ExactMeshBoolean(Invariance.Transformed(a, s), Invariance.Transformed(b, s), Ops.Union);
            Assert.True(t.Compute(), $"{s.Name}: {t.Error}");
            Assert.Equal(0, t.SimplifyKernelFallbacks);
            ResultChecks.AssertClean(t.Result);
            if (s.IsExact && s != Similarity.Identity) {
                var t0 = new ExactMeshBoolean(a, b, Ops.Union);
                Assert.True(t0.Compute(), t0.Error);
                Assert.Equal(AlphaWrapManifoldStepTests.Hash(t0.Result), AlphaWrapManifoldStepTests.Hash(Invariance.MappedBack(t.Result, s)));
            }
        }

        // the differential test of V2 (coordinator 2026-12-07): random flat regions, simplified by V2 and by the ear clip with the local
        // pass alone (master), from the same arrangement. The same removals, vertex set and triangle count; every triangle strictly
        // counter-clockwise in its region; and every edge of one result that the other lacks is the diagonal of a cocircular quad in its
        // own result (exact incircle 0): the two differ only where a tie is broken differently. Regions: the coplanar faces of random
        // axis-aligned boxes (sizes on a 1/8 grid, so not all points are on one lattice), unioned without simplification, the new points
        // removable
        [Fact]
        public void RandomFlatRegions_DifferFromTheEarClipOnlyAtCocircularTies()
        {
            int ties = 0, removed = 0;
            for (int seed = 1; seed <= 40; ++seed) {
                var rnd = new Random(seed);
                var corners = new HashSet<Vector3d>();
                DMesh3 Box() {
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
                var v2 = new ExactPlanarSimplify(arr, tris, source, flipped);
                v2.Run(keep);
                var ear = new ExactPlanarSimplify(arr, tris, source, flipped) { KernelEars = false };
                ear.Run(keep);
                Assert.Equal(0, v2.KernelFallbacks);
                Assert.Equal(ear.Removed, v2.Removed);
                removed += v2.Removed;
                List<Index3i> r2 = v2.Result(), re = ear.Result();
                List<int> g2 = v2.ResultGroups(), ge = ear.ResultGroups();
                Assert.Equal(re.Count, r2.Count);
                Assert.True(new HashSet<int>(re.SelectMany(t => new[] { t.a, t.b, t.c })).SetEquals(r2.SelectMany(t => new[] { t.a, t.b, t.c })), $"seed {seed}: vertex sets differ");
                for (int i = 0; i < r2.Count; ++i)
                    Assert.True(v2.orient(g2[i], r2[i].a, r2[i].b, r2[i].c) > 0, $"seed {seed}: triangle {r2[i]}");
                ties += OnlyTies(v2, r2, g2, re, $"seed {seed}, V2");
                ties += OnlyTies(ear, re, ge, r2, $"seed {seed}, ear clip");
            }
            Assert.True(removed > 100, "removals: " + removed);
            Assert.True(ties > 0, "the cases have cocircular ties");
        }

        static long Key(int a, int b) => ((long)Math.Min(a, b) << 32) | (uint)Math.Max(a, b);

        // the edges of r that other lacks: each between two triangles of one group whose quad is cocircular; returns their number
        static int OnlyTies(ExactPlanarSimplify s, List<Index3i> r, List<int> g, List<Index3i> other, string what)
        {
            var otherEdges = new HashSet<long>();
            foreach (Index3i t in other)
                for (int k = 0; k < 3; ++k)
                    otherEdges.Add(Key(t[k], t[(k + 1) % 3]));
            var at = new Dictionary<long, List<int>>();
            for (int i = 0; i < r.Count; ++i)
                for (int k = 0; k < 3; ++k) {
                    long e = Key(r[i][k], r[i][(k + 1) % 3]);
                    if (at.TryGetValue(e, out List<int> l) == false)
                        at[e] = l = new List<int>();
                    l.Add(i);
                }
            int n = 0;
            foreach (var kv in at) {
                if (otherEdges.Contains(kv.Key))
                    continue;
                Assert.True(kv.Value.Count == 2 && g[kv.Value[0]] == g[kv.Value[1]], $"{what}: edge {kv.Key} is not inside one region");
                int x = (int)(kv.Key >> 32), y = (int)(kv.Key & 0xFFFFFFFF);
                int p = Third(r[kv.Value[0]], x, y), q = Third(r[kv.Value[1]], x, y);
                Assert.True(s.incircle(g[kv.Value[0]], x, y, p, q) == 0, $"{what}: the edge {x} - {y} differs and its quad is not cocircular");
                n++;
            }
            return n;
        }

        static int Third(Index3i t, int x, int y) => t.a != x && t.a != y ? t.a : (t.b != x && t.b != y ? t.b : t.c);
    }
}
